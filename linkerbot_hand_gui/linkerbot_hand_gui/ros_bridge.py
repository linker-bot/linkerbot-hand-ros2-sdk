"""Observe existing ROS drivers; the browser gateway never opens a CAN device."""

from __future__ import annotations

import json
import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from linkerbot_hand_ros.client import HandCommandClient
from linkerbot_hand_ros.qos import METADATA_QOS, STATE_QOS
from rcl_interfaces.srv import GetParameters, ListParameters, SetParametersAtomically
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from linkerbot_hand_gui.store import MAX_DEVICES, StateStore
from linkerbot_hand_msgs.msg import (
    HandDeviceInfo,
    HandForceField,
    HandJointState,
    HandTactileSensorState,
    HandTactileState,
    HandTelemetry,
)
from linkerbot_hand_msgs.srv import ConfigureCAN, SubmitCommand

from .wire import to_wire

_FORCE_FIELDS = (
    "fn",
    "fns",
    "ft",
    "fts",
    "fd",
    "fds",
    "px",
    "xyz",
    "xs",
    "ys",
    "zs",
    "t",
)
_VECTOR_RATES = tuple(f"force_{name}_hz" for name in ("xyz", "xs", "ys", "zs", "t"))
_PARAMETERS = (
    "transport_json",
    "protocol",
    "angles_hz",
    "force_hz",
    *(f"force_{name}_hz" for name in _FORCE_FIELDS),
)
_STREAMS = (
    (HandDeviceInfo, "device_info", "device_info", METADATA_QOS),
    (HandJointState, "state/angles", "angles", STATE_QOS),
    (HandTactileState, "state/tactile", "tactile", STATE_QOS),
    (HandTactileSensorState, "state/tactile_sensors", "tactile_sensors", STATE_QOS),
    (HandTelemetry, "state/force", "force", STATE_QOS),
)


def remember_rates(saved, current):
    """Keep the last enabled configuration of each group, including its zeros.

    A positive-only union would resurrect fields disabled by another ROS client.
    """
    for group in (
        ("angles_hz",),
        tuple(k for k in _PARAMETERS if k.startswith("force")),
    ):
        if any(current.get(k, 0) > 0 for k in group):
            for key in group:
                saved[key] = current.get(key, 0.0)


class WebCommandClient(HandCommandClient):
    """Web-only polling control delegates to the existing ROS parameter service."""

    def operate(self, action):
        return self.submit_operation(action)

    def set_polling(self, angles_enabled, force_enabled, **rates):
        return self.configure_polling(angles_enabled, force_enabled, **rates)


@dataclass
class Binding:
    signature: str
    operation_clients: dict = field(default_factory=dict, init=False)
    can_settings: object = field(default=None, init=False)
    operation_ids: dict = field(default_factory=dict, init=False)
    operation_cache: deque = field(default_factory=lambda: deque(maxlen=64), init=False)
    operation_lock: object = field(default_factory=threading.Lock, init=False)
    operation_sequence: int = field(default=0, init=False)
    client: HandCommandClient
    subscriptions: list = field(default_factory=list)
    force_subscriptions: dict = field(default_factory=dict)
    incompatible_force_topics: set = field(default_factory=set)
    parameters: object = None
    setter: object = None
    resume_rates: dict = field(default_factory=dict)
    settings_lock: object = field(default_factory=threading.Lock)
    settings_revision: int = 0
    parameter_list: object = None
    declared_parameters: frozenset | None = None
    settings_busy: bool = False
    closed: bool = False
    pending: object = None
    requested_at: float = 0.0
    absent_at: float | None = None


class RosBridge(Node):
    """Discover typed driver endpoints in the current ROS domain, not CAN buses."""

    def __init__(self, store: StateStore, **kwargs):
        super().__init__("linkerbot_hand_gui", **kwargs)
        description = (
            Path(get_package_share_directory("linkerbot_hand_msgs"))
            / "msg/HandForceField.json"
        )
        try:
            hashes = json.loads(description.read_text())["type_hashes"]
        except FileNotFoundError:
            hashes = ()
        self.force_type_hash = next(
            (
                item["hash_string"]
                for item in hashes
                if item["type_name"] == "linkerbot_hand_msgs/msg/HandForceField"
            ),
            None,
        )
        self.store = store
        self.bindings: dict[str, Binding] = {}
        self.diagnostic_subscription = self.create_subscription(
            DiagnosticArray, "/diagnostics", self._diagnostics, STATE_QOS
        )
        self.timer = self.create_timer(
            0.5, self.refresh_graph, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def _diagnostics(self, message):
        with self.store.lock:
            for status in message.status:
                root = status.name.removesuffix(": hand_driver")
                if root in self.bindings and root in self.store.devices:
                    self.store.devices[root].diagnostics = {
                        "source": "ros2",
                        "level": int.from_bytes(status.level, "little")
                        if isinstance(status.level, bytes)
                        else int(status.level),
                        "message": status.message,
                        "values": {item.key: item.value for item in status.values},
                        "received_at": self.store.clock(),
                    }

    def refresh_graph(self):
        available = {}
        graph = dict(self.get_topic_names_and_types())
        for topic, kinds in graph.items():
            if not topic.endswith("/capabilities") or (
                "linkerbot_hand_msgs/msg/HandCapabilities" not in kinds
            ):
                continue
            root = topic.removesuffix("/capabilities")
            endpoints = self.get_publishers_info_by_topic(topic)
            # An ambiguous node path cannot be a command destination.
            if len(endpoints) != 1:
                continue
            endpoint = endpoints[0]
            owner = f"{endpoint.node_namespace.rstrip('/')}/{endpoint.node_name}"
            if owner == root:
                available[root] = bytes(endpoint.endpoint_gid).hex()
        for root, binding in list(self.bindings.items()):
            signature = available.get(root)
            if signature is None:
                with self.store.lock:
                    device = self.store.devices[root]
                    if device.present:
                        self.store.invalidate(device)
                    device.present = False
                binding.absent_at = binding.absent_at or time.monotonic()
                if time.monotonic() - binding.absent_at >= 2.0:
                    self._remove(root)
            elif signature != binding.signature:
                self._remove(root)
            else:
                binding.absent_at = None
                with self.store.lock:
                    self.store.devices[root].present = True
                self._read_parameters(root, binding)
        for root, signature in sorted(available.items()):
            if root not in self.bindings and len(self.bindings) < MAX_DEVICES:
                self._add(root, signature)
            if root in self.bindings:
                self._refresh_force_streams(root, self.bindings[root], graph)

    def _refresh_force_streams(self, root, binding, graph):
        incompatible = set()
        for name in _FORCE_FIELDS:
            stream = f"force_{name}"
            topic = f"{root}/state/{stream}"
            endpoints = (
                self.get_publishers_info_by_topic(topic) if topic in graph else []
            )
            compatible = bool(endpoints and self.force_type_hash) and all(
                str(getattr(endpoint, "topic_type_hash", None)) == self.force_type_hash
                for endpoint in endpoints
            )
            if compatible and stream not in binding.force_subscriptions:
                binding.force_subscriptions[stream] = self.create_subscription(
                    HandForceField,
                    topic,
                    self._receiver(root, binding, stream),
                    STATE_QOS,
                )
            elif not compatible and stream in binding.force_subscriptions:
                self.destroy_subscription(binding.force_subscriptions.pop(stream))
            if endpoints and not compatible:
                incompatible.add(stream)
        if incompatible and incompatible != binding.incompatible_force_topics:
            self.get_logger().warning(
                f"{root}: unverified HandForceField type on {', '.join(sorted(incompatible))}. "
                "Using compatible tactile streams. Source the same linkerbot_hand_msgs "
                "workspace for driver and GUI to use independent force fields."
            )
        binding.incompatible_force_topics = incompatible

    def _receiver(self, root, binding, stream):
        def receive(message):
            if self.bindings.get(root) is binding:
                observed_at = self.store.clock()
                received_ros = self.get_clock().now().nanoseconds * 1e-9
                payload = to_wire(message)
                meta = payload.get("meta", {})
                stamp = meta.get("collected_at", {})
                collected = stamp.get("sec", 0) + stamp.get("nanosec", 0) * 1e-9
                # ROS stamps stay in the ROS clock domain. Local transfer
                # uses monotonic time; never subtract a monotonic stamp
                # from ROS time. Assumes publisher and gateway share ROS time.
                if collected > 0 and meta.get("valid"):
                    elapsed = received_ros - collected
                    if elapsed >= 0:
                        meta["age_s"] = max(meta.get("age_s") or 0, elapsed)
                self.store._update_owned(root, stream, payload, observed_at=observed_at)

        return receive

    def _add(self, root, signature):
        def capabilities(message):
            if self.bindings.get(root) is binding:
                self.store.capabilities(root, to_wire(message))
                for action in ("enable", "disable"):
                    if (
                        getattr(message.operations, action, False)
                        and action not in binding.operation_clients
                    ):
                        binding.operation_clients[action] = self.create_client(
                            SubmitCommand, f"{root}/{action}"
                        )

        def statuses(message):
            if self.bindings.get(root) is binding:
                self._operation_statuses(root, binding, to_wire(message)["statuses"])

        client = WebCommandClient(
            self,
            root,
            status_capacity=64,
            command_semantics=("angles",),
            on_capabilities=capabilities,
            on_status_batch=statuses,
        )
        binding = Binding(signature, client)

        def configure_can(action, mode, brs, save, serial):
            response = self._call_parameters(
                binding,
                binding.can_settings,
                ConfigureCAN.Request(
                    action=action, mode=mode, brs=brs, save=save, serial_number=serial
                ),
                timeout=12.0,
            )
            if not response.success:
                raise RuntimeError(response.message)
            return to_wire(response)

        client.configure_can = configure_can
        client.submit_operation = lambda action: self._operate_device(
            root, binding, action
        )
        client.configure_polling = lambda angles, force, **rates: self._set_polling(
            root, binding, angles, force, **rates
        )
        try:
            self.store.add(root, client)
        except Exception:
            client.destroy()
            raise
        self.bindings[root] = binding
        try:
            binding.can_settings = self.create_client(
                ConfigureCAN, f"{root}/can_configuration"
            )
            for kind, topic, stream, qos in _STREAMS:
                binding.subscriptions.append(
                    self.create_subscription(
                        kind,
                        f"{root}/{topic}",
                        self._receiver(root, binding, stream),
                        qos,
                    )
                )

            binding.parameters = self.create_client(
                GetParameters, f"{root}/get_parameters"
            )
            binding.parameter_list = self.create_client(
                ListParameters, f"{root}/list_parameters"
            )
            binding.setter = self.create_client(
                SetParametersAtomically, f"{root}/set_parameters_atomically"
            )
            self._read_parameters(root, binding)
        except Exception:
            self._remove(root)
            raise

    def _operation_statuses(self, root, binding, statuses):
        with binding.operation_lock:
            binding.operation_cache.extend(statuses)
            self._record_operation_statuses(root, binding, statuses)

    def _record_operation_statuses(self, root, binding, statuses):
        # Caller holds operation_lock through mapping and publication.
        mapped = []
        for status in statuses:
            sequence = binding.operation_ids.get(str(status["command_id"]))
            if sequence is not None and str(status.get("client_id", "0")) == "0":
                mapped.append(
                    {
                        **status,
                        "client_id": str(binding.client.client_id),
                        "user_sequence": str(sequence),
                    }
                )
                if status["stage"] in (3, 4, 5):
                    binding.operation_ids.pop(str(status["command_id"]), None)
        self.store.command_status(root, [*statuses, *mapped])

    def _operate_device(self, root, binding, action):
        if action not in ("enable", "disable"):
            raise ValueError("不支持的设备操作")
        with binding.operation_lock:
            if len(binding.operation_ids) >= 64:
                raise RuntimeError("设备操作状态尚未完成，请稍后操作")
        response = self._call_parameters(
            binding, binding.operation_clients.get(action), SubmitCommand.Request()
        )
        if not response.accepted:
            raise RuntimeError(
                response.message or response.error_code or "驱动拒绝设备操作"
            )
        with binding.operation_lock:
            # A separate namespace from HandCommandClient's angle sequence.
            binding.operation_sequence += 1
            sequence = 2**52 + binding.operation_sequence
            binding.operation_ids[str(response.command_id)] = sequence
            cached = [
                s
                for s in binding.operation_cache
                if str(s["command_id"]) == str(response.command_id)
            ]
            self.store.command_status(
                root,
                [
                    {
                        "client_id": str(binding.client.client_id),
                        "user_sequence": str(sequence),
                        "command_id": str(response.command_id),
                        "stage": 1,
                        "error_code": "",
                        "error_message": "",
                        "sent_frames": 0,
                    }
                ],
            )
            if cached:
                self._record_operation_statuses(root, binding, cached)
        return SimpleNamespace(
            client_id=binding.client.client_id, user_sequence=sequence
        )

    def _read_parameters(self, root, binding):
        with binding.settings_lock:
            if binding.closed or binding.settings_busy:
                return
            revision = binding.settings_revision
        now = time.monotonic()
        listing = binding.declared_parameters is None
        client = binding.parameter_list if listing else binding.parameters
        if binding.pending is not None:
            if now - binding.requested_at > 2.0:
                client.remove_pending_request(binding.pending)
                binding.pending.cancel()
                binding.pending = None
            return
        if now - binding.requested_at < 2.0 or not client.service_is_ready():
            return
        binding.requested_at = now
        names = [
            k
            for k in (*_PARAMETERS, "discovered_backend", "discovered_channel")
            if k not in (*_VECTOR_RATES, "discovered_backend", "discovered_channel")
            or (binding.declared_parameters and k in binding.declared_parameters)
        ]
        request = (
            ListParameters.Request() if listing else GetParameters.Request(names=names)
        )
        binding.pending = client.call_async(request)

        def complete(future):
            if self.bindings.get(root) is not binding or future is not binding.pending:
                return
            binding.pending = None
            if future.cancelled() or future.exception() is not None:
                return
            if listing:
                binding.declared_parameters = frozenset(future.result().result.names)
                binding.requested_at = 0.0
                return
            values = {}
            result = future.result().values
            for name, value in zip(names, result):
                if value.type == 3:
                    values[name] = value.double_value
                elif value.type == 2:
                    values[name] = value.integer_value
                elif value.type == 4:
                    values[name] = value.string_value
            try:
                transport = json.loads(values.pop("transport_json", "{}"))
                if not isinstance(transport, dict):
                    transport = {}
            except (ValueError, TypeError):
                transport = {}
            backend = values.pop("discovered_backend", "")
            channel = values.pop("discovered_channel", "")
            if backend and channel:
                transport = {"backend": backend, "channel": channel}
            values["transport"] = {
                key: transport[key]
                for key in (
                    "backend",
                    "channel",
                    "port",
                    "can_fd",
                    "can_type",
                    "bitrate",
                    "data_bitrate",
                )
                if key in transport
            }
            with binding.settings_lock:
                if (
                    binding.closed
                    or binding.settings_busy
                    or revision != binding.settings_revision
                ):
                    return
                rate_names = [
                    k
                    for k in names
                    if k.endswith("_hz") and (k not in _VECTOR_RATES or k in values)
                ]
                configurable = all(
                    isinstance(values.get(k), (int, float))
                    and math.isfinite(values[k])
                    and values[k] >= 0
                    for k in rate_names
                )
                if configurable:
                    remember_rates(binding.resume_rates, values)
                values.update(
                    polling_configurable=configurable,
                    polling_uncertain=not configurable,
                    angles_resume_hz=binding.resume_rates.get("angles_hz", 50.0),
                    force_resume_hz=max(
                        [
                            v
                            for k, v in binding.resume_rates.items()
                            if k.startswith("force")
                        ]
                        or [30.0]
                    ),
                )
                with self.store.lock:
                    if self.bindings.get(root) is binding:
                        self.store.devices[root].connection = values

        binding.pending.add_done_callback(complete)

    @staticmethod
    def _call_parameters(binding, client, request, timeout=2.0):
        with binding.settings_lock:
            if binding.closed:
                raise RuntimeError("设备连接已关闭")
            if client is None or not client.service_is_ready():
                raise RuntimeError("ROS 参数服务尚未就绪")
            future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        deadline = time.monotonic() + timeout
        while not done.wait(0.05):
            if binding.closed or time.monotonic() >= deadline:
                break
        if binding.closed or not done.is_set():
            client.remove_pending_request(future)
            future.cancel()
            raise RuntimeError("ROS 管理请求超时；可能已经生效，请核对状态，不自动重试")
        if future.cancelled():
            raise RuntimeError("ROS 查询设置已取消")
        if future.exception() is not None:
            raise RuntimeError(str(future.exception()))
        return future.result()

    def _set_polling(self, root, binding, angles, force, **rates):
        with binding.settings_lock:
            if binding.closed:
                raise RuntimeError("设备连接已关闭")
            binding.settings_revision += 1
            binding.settings_busy = True
        try:
            return self._apply_polling(binding, angles, force, **rates)
        finally:
            with binding.settings_lock:
                binding.settings_revision += 1
                binding.settings_busy = False

    def _apply_polling(self, binding, angles, force, *, angles_hz=None, force_hz=None):
        # Runs on a command worker, never on the ROS executor thread.
        names = [
            name
            for name in _PARAMETERS
            if (name == "angles_hz" or name.startswith("force"))
            and (
                name not in _VECTOR_RATES or name in (binding.declared_parameters or ())
            )
        ]
        response = self._call_parameters(
            binding, binding.parameters, GetParameters.Request(names=names)
        )
        if len(response.values) != len(names):
            raise RuntimeError("驱动返回的查询参数数量不匹配")
        current = {}
        for name, value in zip(names, response.values):
            if value.type == 0 and name in _VECTOR_RATES:
                continue
            if value.type not in (2, 3):
                raise RuntimeError(f"驱动未提供查询参数: {name}")
            current[name] = float(
                value.double_value if value.type == 3 else value.integer_value
            )
            if not math.isfinite(current[name]) or current[name] < 0:
                raise RuntimeError(f"驱动查询参数无效: {name}")
        with binding.settings_lock:
            remember_rates(binding.resume_rates, current)
            saved = dict(binding.resume_rates)
        if angles_hz is not None:
            saved["angles_hz"] = angles_hz
        if force_hz is not None:
            for name in current:
                if name.startswith("force"):
                    saved[name] = 0.0
            saved["force_hz"] = force_hz
        rates = {"angles_hz": saved.get("angles_hz", 50.0) if angles else 0.0}
        rates.update(
            {
                name: saved.get(name, 0.0) if force else 0.0
                for name in current
                if name.startswith("force")
            }
        )
        if force and not any(v > 0 for k, v in rates.items() if k.startswith("force")):
            rates["force_hz"] = 30.0
        request = SetParametersAtomically.Request(
            parameters=[
                Parameter(name, value=value).to_parameter_msg()
                for name, value in rates.items()
            ]
        )
        result = self._call_parameters(binding, binding.setter, request).result
        if not result.successful:
            raise RuntimeError(result.reason or "驱动拒绝查询设置")
        with binding.settings_lock:
            remember_rates(binding.resume_rates, rates)
        return {
            **rates,
            "polling_configurable": True,
            "angles_resume_hz": saved.get("angles_hz", 50.0),
            "force_resume_hz": max(
                [v for k, v in saved.items() if k.startswith("force")] or [30.0]
            ),
        }

    def _remove(self, root):
        binding = self.bindings.pop(root)
        with binding.settings_lock:
            binding.closed = True
        # Stop accepting commands before destroying any publisher.
        with self.store.lock:
            device = self.store.devices[root]
            self.store.remove(root)
        if binding.pending is not None:
            client = (
                binding.parameter_list
                if binding.declared_parameters is None
                else binding.parameters
            )
            client.remove_pending_request(binding.pending)
            binding.pending.cancel()
        for subscription in (
            *binding.subscriptions,
            *binding.force_subscriptions.values(),
        ):
            self.destroy_subscription(subscription)
        with device.control_lock:
            if binding.parameters is not None:
                self.destroy_client(binding.parameters)
            if binding.parameter_list is not None:
                self.destroy_client(binding.parameter_list)
            if binding.setter is not None:
                self.destroy_client(binding.setter)
            for operation_client in binding.operation_clients.values():
                self.destroy_client(operation_client)
            if binding.can_settings is not None:
                self.destroy_client(binding.can_settings)
            binding.client.destroy()

    def close(self):
        self.destroy_timer(self.timer)
        for root in list(self.bindings):
            self._remove(root)
        self.destroy_node()


class RosRuntime:
    """Own a single background executor and deterministically release its node."""

    def __init__(self, store, context):
        store.runtime_state(backend="ros2", state="running")
        self.node = RosBridge(store, context=context)
        self.executor = SingleThreadedExecutor(context=context)
        self.executor.add_node(self.node)
        self.error: BaseException | None = None
        self.thread = threading.Thread(target=self._spin, name="hand-web-ros")
        self._closed = False

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as error:
            self.error = error
            self.node.store.runtime_state(state="failed", error=str(error))
            logging.getLogger(__name__).exception("Web gateway ROS executor stopped")
            with self.node.store.lock:
                for device in self.node.store.devices.values():
                    device.present = False

    def start(self):
        self.thread.start()

    def close(self):
        if self._closed:
            return
        if not self.executor.shutdown(timeout_sec=5.0):
            raise RuntimeError("ROS executor did not stop within 5 s")
        if self.thread.ident is not None:
            self.thread.join(timeout=5.0)
        if self.thread.is_alive():
            raise RuntimeError("ROS thread did not stop")
        self.node.close()
        self._closed = True
        self.node.store.runtime_state(state="stopped")
