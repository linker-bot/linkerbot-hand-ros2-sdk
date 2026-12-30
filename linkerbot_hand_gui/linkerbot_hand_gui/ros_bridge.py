"""Observe existing ROS drivers; the browser gateway never opens a CAN device."""

from __future__ import annotations

import inspect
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
from rclpy.executors import (
    ExternalShutdownException,
    SingleThreadedExecutor,
    await_or_execute,
)
from rclpy.node import Node, NodeNameNonExistentError
from rclpy.parameter import Parameter
from rclpy.subscription import Subscription
from sensor_msgs.msg import JointState

from linkerbot_hand_gui.store import MAX_DEVICES, RequestError, StateStore
from linkerbot_hand_msgs import msg as ros_messages
from linkerbot_hand_msgs import srv as ros_services
from linkerbot_hand_msgs.msg import (
    HandCommandStatusBatch,
    HandDeviceInfo,
    HandForceField,
    HandJointState,
    HandStallProtectionState,
    HandStateTelemetry,
)
from linkerbot_hand_msgs.srv import (
    ConfigureCAN,
    GetDeviceInfo,
    SetRawValues,
    SubmitCommand,
)

from .driver_catalog import SERVICES, driver_interfaces
from .polling import (
    FORCE_FIELDS,
    FORCE_RATES,
    RATE_STREAMS,
    check_force_rates,
    checked_rates,
    mark_resumed_samples,
    shortcut_rates,
)
from .poses import pose_unavailable
from .wire import to_wire

_ECHO_PARAMETERS = ("angle_echo_test", "command_rate_hz")
_PARAMETERS = ("transport_json", "protocol", *RATE_STREAMS)
_STREAMS = (
    (HandDeviceInfo, "device_info", "device_info", METADATA_QOS),
    (HandJointState, "state/angles", "angles", STATE_QOS),
    (JointState, "joint_states", "joint_states", STATE_QOS),
    (
        HandStallProtectionState,
        "state/stall_protection",
        "stall_protection",
        METADATA_QOS,
    ),
    *(
        (HandStateTelemetry, f"state/{name}", name, STATE_QOS)
        for name in (
            "measured_speeds",
            "currents",
            "torques",
            "temperatures",
            "voltages",
        )
    ),
)
if hasattr(ros_messages, "HandFaultState"):
    _STREAMS += ((ros_messages.HandFaultState, "state/faults", "faults", STATE_QOS),)

_ACK_TIMEOUT_S = 2.0
_STATUS_TIMEOUT_S = 30.0
_MAX_PENDING = 64
_MAX_READ_INTERVAL_S = 16.0

_OBSERVED_TOPICS = (
    *((kind, suffix, name) for kind, suffix, name, _ in _STREAMS),
    (HandCommandStatusBatch, "command/status", "status"),
)


def _angle_rates(previous, values, now):
    """Differentiate driver counters once per diagnostic, never per Web frame."""
    before = previous.get("values", {})
    elapsed = now - previous.get("received_at", now)
    # A stale interval, reconnect or polling change needs a new baseline.
    if (
        not 0 < elapsed <= 3
        or not values.get("connection_generation")
        or any(
            v.get("connected", "").lower() != "true"
            or v.get("connection_state", "connected").lower() != "connected"
            or v.get("identity_verified", "true").lower() != "true"
            for v in (before, values)
        )
        or any(
            before.get(key) != values.get(key)
            for key in (
                "connection_generation",
                "channel_angles_requested_hz",
                "angle_echo_test.running",
            )
        )
    ):
        return {}
    rates = {}
    for name, key in (
        ("dispatch_hz", "command_angle_target_dispatched"),
        ("feedback_hz", "channel_angles_command_feedback_samples"),
        ("read_hz", "channel_angles_completed_reads"),
    ):
        try:
            start, end = int(before[key]), int(values[key])
        except (KeyError, ValueError):
            continue
        if 0 <= start <= end < 2**64:
            rates[name] = (end - start) / elapsed
    return rates


def remember_rates(saved, current):
    """Keep the last enabled configuration of each group, including its zeros.

    A positive-only union would resurrect fields disabled by another ROS client.
    """
    for group in (("angles_hz",), FORCE_RATES):
        if any(current.get(k, 0) > 0 for k in group):
            for key in group:
                saved[key] = current.get(key, 0.0)


def _resume_rates(saved, current):
    """Only offer shortcuts that can actually restore a declared parameter."""
    return {
        "angles_resume_hz": (
            saved.get("angles_hz", 50.0) if "angles_hz" in current else 0.0
        ),
        "force_resume_hz": max(
            (saved[k] for k in FORCE_RATES if k in current and k in saved),
            default=30.0 if "force_hz" in current else 0.0,
        ),
    }


class WebCommandClient(HandCommandClient):
    """Delegate web operations to clients owned by the ROS executor."""

    def _update_description(self, message, message_info):
        if not self.binding.accepts_source("description", message_info):
            return
        # DDS publication time is independent of ROS/simulation acquisition time.
        # The driver publishes its new connection description before state.
        if self._description is not None and (
            message.connection_generation < self._description.connection_generation
        ):
            return
        self.description_source_timestamp = message_info.get("source_timestamp", 0)
        super()._update_description(message)

    def _update_status_batch(self, message, message_info):
        if self.binding.accepts_source("status", message_info):
            super()._update_status_batch(message)

    def is_ready(self, semantic="angles"):
        sources = self.binding.sources
        return (
            "status" in sources
            and (semantic != "angles" or "angles" in sources)
            and super().is_ready(semantic)
        )

    def operate(self, action):
        return self.submit_operation(action)

    def request_service(self, name, values=None):
        return self.call_driver_service(name, values)

    def force_set_angles(self, target):
        return self.submit_forced_target(target)

    def set_polling(self, angles_enabled, force_enabled, **rates):
        return self.configure_polling(angles_enabled, force_enabled, **rates)

    def set_angle_echo(self, enabled, lease=""):
        return self.configure_angle_echo(enabled, lease)


@dataclass
class PendingCommand:
    sequence: int
    driver_sequence: int
    terminal: dict | None = None
    require_ack: bool = False
    deadline: float = field(
        default_factory=lambda: time.monotonic() + _STATUS_TIMEOUT_S
    )


@dataclass
class Binding:
    signature: str
    sources: dict = field(default_factory=dict, init=False)
    operation_clients: dict = field(default_factory=dict, init=False)
    identity_client: object = field(default=None, init=False)
    identity_future: object = field(default=None, init=False)
    identity_generation: str | None = field(default=None, init=False)
    identity_pending_generation: str | None = field(default=None, init=False)
    identity_deadline: float = field(default=0.0, init=False)
    identity_attempt_generation: str | None = field(default=None, init=False)
    identity_retry_at: float = field(default=0.0, init=False)
    identity_interval: float = field(default=0.0, init=False)
    angle_read_generation: str | None = field(default=None, init=False)
    angle_read_future: object = field(default=None, init=False)
    angle_read_deadline: float = field(default=0.0, init=False)
    state_generation: int | None = field(default=None, init=False)
    state_source_floor: int | None = field(default=None, init=False)
    sample_number: int = field(default=0, init=False)
    can_settings: object = field(default=None, init=False)
    operation_ids: dict = field(default_factory=dict, init=False)
    operation_cache: deque = field(default_factory=lambda: deque(maxlen=64), init=False)
    operation_lock: threading.Condition = field(
        default_factory=threading.Condition, init=False
    )
    operation_sequence: int = field(default=0, init=False)
    operation_epoch: int = field(default=0, init=False)
    command_ranges: dict = field(default_factory=dict, init=False)
    channels: dict = field(default_factory=dict, init=False)
    client: HandCommandClient
    subscriptions: list = field(default_factory=list)
    force_subscriptions: dict = field(default_factory=dict)
    force_sources: dict = field(default_factory=dict, init=False)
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
    parameter_interval: float = 0.0
    absent_at: float | None = None

    def accepts_source(self, name, info):
        # Older rclpy versions lack per-sample publisher GIDs. Still require a
        # single matching publisher in the last graph inspection.
        expected = self.signature if name == "description" else self.sources.get(name)
        if name.startswith("force_"):
            expected = self.force_sources.get(name)
        gid = info.get("publisher_gid")
        return (
            self.absent_at is None
            and expected is not None
            and (gid is None or bytes(gid).hex() == expected)
        )

    def reset_operations(self):
        self.cancel_angle_read()
        self.angle_read_generation = None
        with self.operation_lock:
            self.operation_epoch += 1
            self.operation_ids.clear()
            self.operation_cache.clear()
            self.operation_lock.notify_all()

    def cancel_angle_read(self):
        future, self.angle_read_future = self.angle_read_future, None
        if future is not None:
            self.operation_clients["get_angles"].remove_pending_request(future)
            future.cancel()

    def cancel_parameter_read(self):
        future, self.pending = self.pending, None
        if future is not None:
            client = (
                self.parameter_list
                if self.declared_parameters is None
                else self.parameters
            )
            client.remove_pending_request(future)
            future.cancel()


class RosBridge(Node):
    """Discover typed driver endpoints in the current ROS domain, not CAN buses."""

    def __init__(self, store: StateStore, **kwargs):
        super().__init__("linkerbot_hand_gui", **kwargs)
        share = Path(get_package_share_directory("linkerbot_hand_msgs"))
        self.force_type_hashes = {}
        for kind in (HandForceField,):
            name = kind.__name__
            try:
                hashes = json.loads((share / f"msg/{name}.json").read_text())[
                    "type_hashes"
                ]
            except FileNotFoundError:
                continue
            self.force_type_hashes[name] = next(
                (
                    item["hash_string"]
                    for item in hashes
                    if item["type_name"] == f"linkerbot_hand_msgs/msg/{name}"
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
                if status.name.endswith(": hand_driver"):
                    root = status.name.removesuffix(": hand_driver")
                    attribute = "diagnostics"
                elif status.name.endswith(": faults"):
                    root = status.name.removesuffix(": faults")
                    attribute = "faults"
                else:
                    continue
                if root not in self.bindings or root not in self.store.devices:
                    continue
                device = self.store.devices[root]
                now = self.store.clock()
                values = {item.key: item.value for item in status.values}
                sample = {
                    "source": "ros2",
                    "level": int.from_bytes(status.level, "little")
                    if isinstance(status.level, bytes)
                    else int(status.level),
                    "message": status.message,
                    "values": values,
                    "received_at": now,
                }
                if attribute == "diagnostics":
                    sample["angle_rates"] = _angle_rates(
                        device.diagnostics, values, now
                    )
                setattr(device, attribute, sample)

    def refresh_graph(self):
        available = {}
        graph = dict(self.get_topic_names_and_types())
        for topic, kinds in graph.items():
            if not topic.endswith("/_internal/description") or (
                "linkerbot_hand_msgs/msg/HandDeviceDescription" not in kinds
            ):
                continue
            root = topic.removesuffix("/_internal/description")
            endpoints = self.get_publishers_info_by_topic(topic)
            # An ambiguous node path cannot be a command destination.
            if len(endpoints) != 1:
                continue
            endpoint = endpoints[0]
            owner = f"{endpoint.node_namespace.rstrip('/')}/{endpoint.node_name}"
            if (
                owner == root
                and endpoint.topic_type
                == "linkerbot_hand_msgs/msg/HandDeviceDescription"
            ):
                available[root] = bytes(endpoint.endpoint_gid).hex()
        for root, binding in list(self.bindings.items()):
            signature = available.get(root)
            if signature is None:
                with self.store.lock:
                    device = self.store.devices[root]
                    if device.present:
                        # Keep identity while this publisher is briefly absent.
                        # A different publisher GID removes the whole binding.
                        self.store.invalidate(device, preserve_identity=True)
                    device.present = False
                binding.reset_operations()
                binding.sources = {}
                _cancel_identity_request(binding)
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
                binding = self.bindings[root]
                self._refresh_force_streams(root, binding, graph)
                self._refresh_interfaces(root, binding)
                self._expire_operations(root, binding)
                if binding.state_generation is not None:
                    self._refresh_identity(root, binding)
                    self._refresh_initial_angles(root, binding)

    def _refresh_interfaces(self, root, binding):
        namespace, _, node = root.rpartition("/")
        owner = (node, namespace or "/")
        try:
            servers = dict(self.get_service_names_and_types_by_node(*owner))
            publishers = dict(self.get_publisher_names_and_types_by_node(*owner))
            subscribers = dict(self.get_subscriber_names_and_types_by_node(*owner))
        except NodeNameNonExistentError:
            servers, publishers, subscribers = {}, {}, {}
        # Inspect only endpoints the named node advertises, once per graph
        # tick. High-rate callbacks compare cached GIDs without querying DDS.
        sources = {}
        for kind, suffix, name in _OBSERVED_TOPICS:
            path = f"{root}/{suffix}"
            if path not in publishers:
                continue
            endpoints = self.get_publishers_info_by_topic(path)
            expected = f"{kind.__module__.split('.')[0]}/msg/{kind.__name__}"
            if (
                len(endpoints) != 1
                or endpoints[0].topic_type != expected
                or (endpoints[0].node_name, endpoints[0].node_namespace) != owner
            ):
                publishers.pop(path)
                continue
            sources[name] = bytes(endpoints[0].endpoint_gid).hex()
        lost = {
            name for name, gid in binding.sources.items() if sources.get(name) != gid
        }
        binding.sources = sources
        if lost.intersection(("status", "angles")):
            binding.reset_operations()
        with self.store.lock:
            device = self.store.devices[root]
            if "angles" in lost or "status" in lost:
                self.store.invalidate(device, preserve_identity=True)
            for name in lost:
                if name != "device_info" or binding.identity_generation is None:
                    device.samples.pop(name, None)
            if device.description is None:
                return
            info = device.samples.get("device_info")
            description = device.description or {}
            identity = (
                info.payload
                if info
                and info.identity_generation == description.get("connection_generation")
                else {}
            )
        interfaces = driver_interfaces(
            root,
            binding,
            description,
            identity,
            _STREAMS,
            publishers,
            subscribers,
            servers,
        )
        for name in tuple(interfaces["services"]):
            path = f"{root}/{name}"
            needs_status = (
                SERVICES[name] in (SetRawValues, SubmitCommand)
                or name == "force_set_angles"
            )
            if (
                (needs_status and "status" not in sources)
                or (name == "force_set_angles" and "angles" not in sources)
                or (hasattr(self, "count_services") and self.count_services(path) != 1)
            ):
                interfaces["services"].remove(name)
                if SERVICES[name] is SetRawValues:
                    interfaces["writers"].pop(name[4:], None)
                continue
            if (
                name not in ("get_device_info", "can_configuration")
                and name not in binding.operation_clients
            ):
                binding.operation_clients[name] = self.create_client(
                    SERVICES[name], path
                )
        with self.store.lock:
            if "status" not in sources:
                interfaces["writers"] = {}
            device.interfaces = interfaces

    def _refresh_force_streams(self, root, binding, graph):
        with self.store.lock:
            description = self.store.devices[root].description or {}
            current_schema = bool(description.get("joints"))
        incompatible = set()
        for name in FORCE_FIELDS:
            stream = f"force_{name}"
            topic = f"{root}/state/{stream}"
            endpoints = (
                self.get_publishers_info_by_topic(topic) if topic in graph else []
            )
            kind = HandForceField
            type_name = kind.__name__
            local_hash = self.force_type_hashes.get(type_name)
            endpoint = endpoints[0] if len(endpoints) == 1 else None
            compatible = (
                endpoint is not None
                and endpoint.topic_type == f"linkerbot_hand_msgs/msg/{type_name}"
                and f"{endpoint.node_namespace.rstrip('/')}/{endpoint.node_name}"
                == root
                and (
                    bool(local_hash) and str(endpoint.topic_type_hash) == local_hash
                    if hasattr(endpoint, "topic_type_hash")
                    else current_schema
                )
            )
            gid = bytes(endpoint.endpoint_gid).hex() if compatible else None
            if stream in binding.force_sources and binding.force_sources[stream] != gid:
                del binding.force_sources[stream]
                with self.store.lock:
                    device = self.store.devices[root]
                    device.samples.pop(stream, None)
                    device.samples_before_polling.pop(stream, None)
            if compatible:
                binding.force_sources[stream] = gid
            if compatible and stream not in binding.force_subscriptions:
                binding.force_subscriptions[stream] = self.create_subscription(
                    kind,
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
                f"{root}: unverified tactile publisher on {', '.join(sorted(incompatible))}. "
                "Check for duplicate publishers and source the same linkerbot_hand_msgs "
                "workspace for driver and GUI to use independent force fields."
            )
        binding.incompatible_force_topics = incompatible

    def _receiver(self, root, binding, stream):
        def receive(message, message_info):
            if not binding.accepts_source(stream, message_info):
                return
            if self.bindings.get(root) is binding:
                observed_at = self.store.clock()
                received_ros = self.get_clock().now().nanoseconds * 1e-9
                payload = to_wire(message)
                if stream == "device_info" and "meta" not in payload:
                    # Same topic remains useful with drivers which omit the service.
                    # After a reconnect only the generation-guarded service can refresh it.
                    if binding.identity_generation is None:
                        self.store.static_identity(root, payload, initial_only=True)
                    return
                if "header" in payload:
                    # A queued sample from the previous connection must never be
                    # relabelled with the latest description generation. Equal or
                    # unavailable publication timestamps are ambiguous: discard.
                    if (
                        binding.state_source_floor is None
                        or message_info.get("source_timestamp", 0)
                        <= binding.state_source_floor
                    ):
                        return
                    with self.store.lock:
                        description = self.store.devices[root].description
                        if description is None:
                            return
                        generation = description["connection_generation"]
                    binding.sample_number += 1
                    payload["meta"] = {
                        "collected_at": payload["header"]["stamp"],
                        "connection_generation": generation,
                        "sequence": str(binding.sample_number),
                    }
                stamp = payload.get("meta", {}).get("collected_at", {})
                collected = stamp.get("sec", 0) + stamp.get("nanosec", 0) * 1e-9
                # ROS stamps stay in the ROS clock domain. Local transfer
                # uses monotonic time; never subtract a monotonic stamp
                # from ROS time. Assumes publisher and gateway share ROS time.
                elapsed = received_ros - collected
                initial_age = elapsed if elapsed >= 0 else math.inf
                self.store._update_owned(
                    root,
                    stream,
                    payload,
                    observed_at=observed_at,
                    initial_age_s=initial_age,
                )

        return receive

    def _refresh_initial_angles(self, root, binding):
        """Initialize each connection once, independently of browsers and polling."""
        with self.store.lock:
            device = self.store.devices[root]
            description = device.description or {}
            generation = description.get("connection_generation")
            available = (
                device.present
                and description.get("verified")
                and generation is not None
                and "get_angles" in device.interfaces.get("services", ())
            )
            epoch = device.epoch
            measured = "angles" in device.samples or device.initial_angles is not None
        if binding.angle_read_future is not None and (
            not available
            or measured
            or generation != binding.angle_read_generation
            or time.monotonic() >= binding.angle_read_deadline
        ):
            binding.cancel_angle_read()
        if not available or measured or generation == binding.angle_read_generation:
            return
        client = binding.operation_clients["get_angles"]
        try:
            if not client.service_is_ready():
                return
            binding.angle_read_generation = generation
            binding.angle_read_deadline = time.monotonic() + 1.5
            future = client.call_async(
                ros_services.GetRawValues.Request(timeout_s=0.75)
            )
        except RuntimeError:
            # A driver can disappear between discovery and submission.
            return
        binding.angle_read_future = future

        def received(done):
            if (
                self.bindings.get(root) is not binding
                or binding.angle_read_future is not done
            ):
                return
            binding.angle_read_future = None
            if (
                done.cancelled()
                or time.monotonic() >= binding.angle_read_deadline
                or done.exception() is not None
                or not done.result().success
            ):
                return
            try:
                self.store.seed_angles(root, epoch, generation, list(done.result().raw))
            except RequestError:
                # A partial or out-of-range reply is not a usable hand posture.
                return

        future.add_done_callback(received)

    def _refresh_identity(self, root, binding):
        with self.store.lock:
            device = self.store.devices[root]
            description = device.description
            if description is None or "get_device_info" not in device.interfaces.get(
                "services", ()
            ):
                _cancel_identity_request(binding)
                return
            generation = description["connection_generation"]
        now = time.monotonic()
        if binding.identity_future is not None:
            if (
                binding.identity_pending_generation == generation
                and now < binding.identity_deadline
            ):
                return
            _cancel_identity_request(binding)
        if binding.identity_generation == generation:
            return
        if binding.identity_attempt_generation != generation:
            binding.identity_attempt_generation = generation
            binding.identity_interval = 0.0
            binding.identity_retry_at = 0.0
        elif now < binding.identity_retry_at:
            return
        # Schedule from submission, including immediately failed or cancelled
        # reads. A new generation gets a fresh probe.
        try:
            if not binding.identity_client.service_is_ready():
                return
            future = binding.identity_client.call_async(
                GetDeviceInfo.Request(timeout_s=0.75)
            )
        except RuntimeError as error:
            logging.getLogger(__name__).warning(
                "%s identity query failed: %s", root, error
            )
            future = None
        binding.identity_interval = min(
            _MAX_READ_INTERVAL_S, max(1.0, binding.identity_interval * 2)
        )
        binding.identity_retry_at = now + binding.identity_interval
        if future is None:
            return
        binding.identity_pending_generation = generation
        binding.identity_deadline = now + 1.0
        binding.identity_future = future

        def received(done):
            if (
                self.bindings.get(root) is not binding
                or binding.identity_future is not done
            ):
                return
            if time.monotonic() >= binding.identity_deadline:
                _cancel_identity_request(binding)
                return
            binding.identity_future = None
            binding.identity_pending_generation = None
            binding.identity_deadline = 0.0
            if (
                done.cancelled()
                or done.exception() is not None
                or not done.result().success
            ):
                return
            with self.store.lock:
                description = self.store.devices[root].description
                if (
                    description is None
                    or description["connection_generation"] != generation
                    or binding.identity_generation == generation
                ):
                    return
                self.store.static_identity(
                    root, to_wire(done.result().info), generation=generation
                )
                binding.identity_generation = generation

        future.add_done_callback(received)

    def _add(self, root, signature):
        def description(message):
            if self.bindings.get(root) is binding:
                generation = message.connection_generation
                if (
                    binding.state_generation is not None
                    and generation < binding.state_generation
                ):
                    return
                if (
                    binding.state_generation != generation
                    or binding.state_source_floor is None
                ):
                    if binding.state_generation != generation:
                        binding.reset_operations()
                        if binding.state_generation is not None:
                            binding.cancel_parameter_read()
                            binding.parameter_interval = 0.0
                    binding.state_generation = generation
                    stamp = client.description_source_timestamp
                    binding.state_source_floor = stamp if stamp > 0 else None
                binding.command_ranges = {
                    cmd.semantic: to_wire(cmd.raw_ranges) for cmd in message.commands
                }
                binding.channels = {
                    stream.semantic: list(stream.channel_names)
                    for stream in message.streams
                }
                self.store.description(root, _web_description(message))

        def statuses(message):
            if self.bindings.get(root) is binding:
                self._operation_statuses(root, binding, to_wire(message)["statuses"])

        client = WebCommandClient(
            self,
            root,
            status_capacity=64,
            on_description=description,
            on_status_batch=statuses,
        )
        binding = Binding(signature, client)
        client.binding = binding

        def configure_can(action, mode, brs, save, serial):
            self._require_service(root, binding, "can_configuration")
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
        client.call_driver_service = lambda name, values: self._request_service(
            root, binding, name, values
        )
        client.submit_forced_target = lambda target: self._force_set_angles(
            root, binding, target
        )
        client.configure_polling = lambda angles, force, **rates: self._set_polling(
            root, binding, angles, force, **rates
        )
        client.configure_angle_echo = lambda enabled, lease: self._set_angle_echo(
            binding, enabled, lease
        )
        try:
            self.store.add(root, client)
        except Exception:
            client.destroy()
            raise
        self.bindings[root] = binding
        try:
            binding.identity_client = self.create_client(
                GetDeviceInfo, f"{root}/get_device_info"
            )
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
            binding.operation_cache.extend(
                s for s in statuses if str(s["client_id"]) == "0"
            )
            self._record_operation_statuses(root, binding, statuses)

    def _unconfirmed(self, root, binding, key, reason):
        # Stage zero is a local tracking outcome, never a ROS command stage.
        pending = binding.operation_ids.pop(key)
        self.store.command_status(
            root,
            [
                {
                    "client_id": str(binding.client.client_id),
                    "user_sequence": str(pending.sequence),
                    "command_id": key,
                    "stage": 0,
                    "error_code": "unconfirmed",
                    "error_message": reason,
                    "sent_frames": 0,
                }
            ],
        )

    def _expire_operations(self, root, binding):
        with binding.operation_lock:
            now = time.monotonic()
            for key, pending in list(binding.operation_ids.items()):
                # Forced targets have their own shorter synchronous ACK deadline.
                if not pending.require_ack and now >= pending.deadline:
                    self._unconfirmed(
                        root, binding, key, "未收到最终状态，请核对设备反馈"
                    )

    def _record_operation_statuses(self, root, binding, statuses):
        # Caller holds operation_lock through mapping and publication.
        mapped = []
        for status in statuses:
            key = str(status["command_id"])
            pending = binding.operation_ids.get(key)
            if (
                pending is None
                or str(status["client_id"]) != "0"
                or str(status["user_sequence"]) != str(pending.driver_sequence)
            ):
                continue
            if (
                pending.require_ack
                and status["stage"] == 3
                and status.get("ack_support") != 1
            ):
                status = {
                    **status,
                    "stage": 0,
                    "transitions": [],
                    "error_message": "驱动不支持 ACK 或未声明确认能力",
                }
            mapped.append(
                {
                    **status,
                    "client_id": str(binding.client.client_id),
                    "user_sequence": str(pending.sequence),
                }
            )
            if status["stage"] in (0, 3, 4, 5) or (
                status["stage"] == 2 and status.get("ack_support") == 0
            ):
                pending.terminal = status
                binding.operation_ids.pop(key)
                binding.operation_lock.notify_all()
        self.store.command_status(root, [*statuses, *mapped])

    def _require_service(self, root, binding, name):
        with self.store.lock:
            device = self.store.devices.get(root)
            if (
                device is None
                or device.client is not binding.client
                or not device.present
                or name not in device.interfaces.get("services", ())
            ):
                raise RuntimeError("当前设备未开放此服务")

    def _request_service(self, root, binding, name, values):
        kind = SERVICES.get(name)
        if kind is None or name in (
            "can_configuration",
            "enable",
            "disable",
            "force_set_angles",
        ):
            raise ValueError("不支持的设备服务")
        self._require_service(root, binding, name)
        if kind is SetRawValues:
            request = kind.Request(raw=[float(value) for value in values])
        elif values is not None:
            raise ValueError("该服务不接收原值")
        elif kind is SubmitCommand:
            request = kind.Request()
        else:
            generation = binding.state_generation
            client = (
                binding.identity_client
                if kind is GetDeviceInfo
                else binding.operation_clients[name]
            )
            result = to_wire(
                self._call_parameters(binding, client, kind.Request(timeout_s=1.0))
            )
            if kind is GetDeviceInfo and result["success"]:
                with self.store.lock:
                    if (
                        self.bindings.get(root) is not binding
                        or generation != binding.state_generation
                        or "get_device_info"
                        not in self.store.devices[root].interfaces.get("services", ())
                    ):
                        raise RuntimeError("查询期间设备连接已变化")
                    self.store.static_identity(
                        root, result["info"], generation=generation
                    )
                    binding.identity_generation = str(generation)
            return result
        response, publication = self._submit_command(root, binding, name, request)
        return {**to_wire(response), "user_sequence": str(publication.user_sequence)}

    def _force_set_angles(self, root, binding, target):
        self._require_service(root, binding, "force_set_angles")
        request_type = ros_services.ForceSetAngles.Request
        request = request_type(
            representation=request_type.REPRESENTATION_RAW,
            values=[float(value) for value in target],
        )
        _, publication = self._submit_command(
            root, binding, "force_set_angles", request, require_ack=True
        )
        return publication

    def _operate_device(self, root, binding, action):
        if action not in ("enable", "disable"):
            raise ValueError("不支持的设备操作")
        if binding.state_generation is not None:
            self._require_service(root, binding, action)
        _, publication = self._submit_command(
            root, binding, action, SubmitCommand.Request()
        )
        return publication

    def _submit_command(self, root, binding, action, request, *, require_ack=False):
        self._expire_operations(root, binding)
        with binding.operation_lock:
            if len(binding.operation_ids) >= _MAX_PENDING and action != "disable":
                raise RuntimeError("设备操作状态尚未完成，请稍后操作")
            epoch = binding.operation_epoch
            # The store serializes service calls per device. Retain only statuses
            # arriving during this call, never a reused ID from an older request.
            binding.operation_cache.clear()
            binding.operation_sequence += 1
            sequence = 2**52 + binding.operation_sequence
            if hasattr(request, "user_sequence"):
                request.user_sequence = sequence
            pending = PendingCommand(
                sequence, getattr(request, "user_sequence", 0), require_ack=require_ack
            )
        response = self._call_parameters(
            binding, binding.operation_clients.get(action), request
        )
        if not response.accepted:
            raise RuntimeError(
                response.message or response.error_code or "驱动拒绝设备操作"
            )
        with binding.operation_lock:
            if epoch != binding.operation_epoch or binding.closed:
                raise RuntimeError("操作期间连接已变化，请核对状态；不会自动重发")
            key = str(response.command_id)
            # A full web history must not block a disable request.
            if len(binding.operation_ids) >= _MAX_PENDING:
                self._unconfirmed(
                    root,
                    binding,
                    next(iter(binding.operation_ids)),
                    "状态记录已满，请核对设备反馈",
                )
            binding.operation_ids[key] = pending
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
            if require_ack:
                # The web worker waits; the ROS executor remains free to deliver
                # either a terminal status or a change of connection.
                binding.operation_lock.wait_for(
                    lambda: (
                        pending.terminal is not None or epoch != binding.operation_epoch
                    ),
                    timeout=_ACK_TIMEOUT_S,
                )
                if epoch != binding.operation_epoch or binding.closed:
                    raise RuntimeError("等待确认期间连接已变化；不会自动重发")
                status = pending.terminal
                if status is None:
                    self._unconfirmed(
                        root, binding, key, "等待强制角度 ACK 超时，请核对设备反馈"
                    )
                    raise RuntimeError(
                        "等待强制角度 ACK 超时，请核对状态；不会自动重发"
                    )
                if status["stage"] != 3:
                    reason = status.get("error_message") or status.get("error_code")
                    reason = (
                        reason
                        or {
                            0: "确认状态无效",
                            2: "不支持 ACK",
                            4: "执行失败",
                            5: "已被取代",
                        }[status["stage"]]
                    )
                    raise RuntimeError(f"强制角度未确认：{reason}；不会自动重发")
        return response, SimpleNamespace(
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
                binding.cancel_parameter_read()
            return
        if now - binding.requested_at < binding.parameter_interval:
            return
        names = [
            k
            for k in (
                *_PARAMETERS,
                *_ECHO_PARAMETERS,
                "discovered_backend",
                "discovered_channel",
            )
            if binding.declared_parameters and k in binding.declared_parameters
        ]
        request = (
            ListParameters.Request() if listing else GetParameters.Request(names=names)
        )
        try:
            if not client.service_is_ready():
                return
            binding.pending = client.call_async(request)
        except RuntimeError as error:
            logging.getLogger(__name__).warning(
                "%s parameter query failed: %s", root, error
            )
            binding.pending = None
        binding.requested_at = now
        binding.parameter_interval = min(
            _MAX_READ_INTERVAL_S, max(2.0, binding.parameter_interval * 2)
        )
        if binding.pending is None:
            return

        def complete(future):
            if self.bindings.get(root) is not binding or future is not binding.pending:
                return
            binding.pending = None
            if future.cancelled() or future.exception() is not None:
                return
            if listing:
                binding.declared_parameters = frozenset(future.result().result.names)
                binding.parameter_interval = 0.0
                return
            binding.parameter_interval = 2.0
            values = {}
            result = future.result().values
            for name, value in zip(names, result):
                if name in RATE_STREAMS and value.type not in (2, 3):
                    continue
                if value.type == 3:
                    values[name] = value.double_value
                elif value.type == 2:
                    values[name] = value.integer_value
                elif value.type == 4:
                    values[name] = value.string_value
                elif value.type == 1:
                    values[name] = value.bool_value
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
                rate_names = [k for k in names if k in RATE_STREAMS]
                configurable = bool(rate_names) and all(
                    type(values.get(k)) in (int, float)
                    and math.isfinite(values[k])
                    and values[k] >= 0
                    for k in rate_names
                )
                if configurable:
                    remember_rates(binding.resume_rates, values)
                values.update(
                    angle_echo_configurable="angle_echo_test" in values
                    and (
                        values["angle_echo_test"]
                        or "angle_echo_renew" in binding.declared_parameters
                    ),
                    polling_configurable=configurable,
                    polling_uncertain=not configurable,
                    **_resume_rates(binding.resume_rates, values),
                )
                with self.store.lock:
                    if self.bindings.get(root) is binding:
                        device = self.store.devices[root]
                        if configurable:
                            mark_resumed_samples(device, values)
                        if device.echo_lease and not values.get("angle_echo_test"):
                            self.store._release(device)
                        device.connection = values

        binding.pending.add_done_callback(complete)

    def _set_angle_echo(self, binding, enabled, lease=""):
        declared = binding.declared_parameters or ()
        if "angle_echo_test" not in declared:
            raise RuntimeError("当前驱动未提供角度收发测试，请更新驱动")
        parameters = []
        if lease:
            if "angle_echo_renew" not in declared:
                raise RuntimeError("当前驱动不支持独立续租，请更新驱动")
            parameters.append(
                Parameter("angle_echo_renew", value=lease).to_parameter_msg()
            )
        elif enabled is None:
            raise RuntimeError("收发测试租约已失效")
        if enabled is not None:
            parameters.append(
                Parameter("angle_echo_test", value=enabled).to_parameter_msg()
            )
            with binding.settings_lock:
                binding.settings_revision += 1
                binding.settings_busy = True
        try:
            request = SetParametersAtomically.Request(parameters=parameters)
            result = self._call_parameters(binding, binding.setter, request).result
            if not result.successful:
                raise RuntimeError(result.reason or "驱动拒绝收发测试设置")
            return {"angle_echo_test": enabled is not False}
        finally:
            if enabled is not None:
                with binding.settings_lock:
                    binding.settings_revision += 1
                    binding.settings_busy = False

    @staticmethod
    def _call_parameters(binding, client, request, timeout=2.0):
        with binding.settings_lock:
            if binding.closed:
                raise RuntimeError("设备连接已关闭")
            if client is None or not client.service_is_ready():
                raise RuntimeError("ROS 服务尚未就绪")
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

    def _apply_polling(
        self, binding, angles, force, *, angles_hz=None, force_hz=None, rates=None
    ):
        # Runs on a command worker, never on the ROS executor thread.
        declared = binding.declared_parameters or ()
        names = [name for name in RATE_STREAMS if name in declared]
        response = self._call_parameters(
            binding, binding.parameters, GetParameters.Request(names=names)
        )
        if not names or len(response.values) != len(names):
            raise RuntimeError("驱动返回的查询参数数量不匹配")
        current = {}
        integers = set()
        for name, value in zip(names, response.values):
            if value.type not in (2, 3):
                raise RuntimeError(f"驱动未提供查询参数: {name}")
            if value.type == 2:
                integers.add(name)
            current[name] = float(
                value.double_value if value.type == 3 else value.integer_value
            )
            if not math.isfinite(current[name]) or current[name] < 0:
                raise RuntimeError(f"驱动查询参数无效: {name}")
        with binding.settings_lock:
            remember_rates(binding.resume_rates, current)
            saved = dict(binding.resume_rates)
        if rates is None:
            rates = shortcut_rates(current, saved, angles, force, angles_hz, force_hz)
        updates = checked_rates(rates, current)
        plan = {**current, **updates}
        check_force_rates(plan)
        for name in integers.intersection(updates):
            value = updates[name]
            if not value.is_integer() or value >= 2**63:
                raise ValueError(f"驱动要求 {name} 为有效整数")
            updates[name] = int(value)
        request = SetParametersAtomically.Request(
            parameters=[
                Parameter(name, value=value).to_parameter_msg()
                for name, value in updates.items()
            ]
        )
        result = self._call_parameters(binding, binding.setter, request).result
        if not result.successful:
            raise RuntimeError(result.reason or "驱动拒绝查询设置")
        with binding.settings_lock:
            remember_rates(binding.resume_rates, plan)
            saved = dict(binding.resume_rates)
        return {
            **plan,
            "polling_configurable": True,
            **_resume_rates(saved, plan),
        }

    def _remove(self, root):
        binding = self.bindings.pop(root)
        with binding.settings_lock:
            binding.closed = True
        binding.reset_operations()
        # Stop accepting commands before destroying any publisher.
        with self.store.lock:
            device = self.store.devices[root]
            self.store.remove(root)
        binding.cancel_parameter_read()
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
            _cancel_identity_request(binding)
            if binding.identity_client is not None:
                self.destroy_client(binding.identity_client)
            if binding.can_settings is not None:
                self.destroy_client(binding.can_settings)
            binding.client.destroy()

    def close(self):
        self.destroy_timer(self.timer)
        for root in list(self.bindings):
            self._remove(root)
        self.destroy_node()


class _HumbleMessageInfoExecutor(SingleThreadedExecutor):
    """Retain DDS metadata discarded by Humble's subscription dispatch.

    Only the Web gateway needs two-argument callbacks on Humble. Keep the
    message and its actual publication timestamp together while dispatching;
    the reconnect guard must never substitute reception time for DDS time.
    Jazzy uses its native message-info support instead of this adapter.
    """

    def _take_subscription(self, sub):
        with sub.handle:
            return sub.handle.take_message(sub.msg_type, sub.raw)

    async def _execute_subscription(self, sub, taken):
        if taken is None:
            return
        message, message_info = taken
        try:
            inspect.signature(sub.callback).bind(message, message_info)
        except TypeError:
            await await_or_execute(sub.callback, message)
        else:
            await await_or_execute(sub.callback, message, message_info)


class RosRuntime:
    """Own a single background executor and deterministically release its node."""

    def __init__(self, store, context):
        store.runtime_state(backend="ros2", state="running")
        self.node = RosBridge(store, context=context)
        executor_type = (
            SingleThreadedExecutor
            if hasattr(Subscription, "CallbackType")
            else _HumbleMessageInfoExecutor
        )
        self.executor = executor_type(context=context)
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


def _cancel_identity_request(binding):
    future = binding.identity_future
    binding.identity_future = None
    binding.identity_pending_generation = None
    binding.identity_deadline = 0.0
    if future is not None:
        binding.identity_client.remove_pending_request(future)
        future.cancel()


def _web_description(message):
    """GUI layout only; raw command tables and query internals stay server-side."""
    value = to_wire(message)
    return {
        **{
            key: value[key]
            for key in (
                "connection_generation",
                "verified",
                "model",
                "side",
                "protocol",
                "transport",
                "angle_command_feedback",
                "sensors",
                "tactile_state",
            )
        },
        "actions": [action for action in ("enable", "disable") if value[action]],
        "pose_unavailable": pose_unavailable(value),
        "joints": [
            {
                "index": index,
                "name": joint["name"],
                "raw_angle_range": joint["raw_range"],
                "percent_mapping": joint["percent"],
            }
            for index, joint in enumerate(value["joints"])
        ],
        "streams": [
            {"semantic": stream["semantic"], "stale_after_s": stream["stale_after_s"]}
            for stream in value["streams"]
        ],
    }
