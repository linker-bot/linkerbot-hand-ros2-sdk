"""Bounded latest-state store and serialized, explicit user commands.

The web server and backend share this owner. A send and a pause use the
same per-device admission guard. There is no periodic target writer, retry, or offline command queue.
"""

from __future__ import annotations

import copy
import math
import secrets
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any, Protocol

HISTORY_SIZE = 240
MAX_DEVICES = 32
MAX_SESSIONS = 16
LEASE_S = 3.0
FEEDBACK_MAX_AGE_S = 2.0
DEVICE_ORIGINS = {1, 2, 3, 4}


class CommandClient(Protocol):
    client_id: int

    def is_ready(self, semantic: str = "angles") -> bool: ...

    def set_angles(self, values): ...

    def operate(self, action: str): ...

    def set_polling(self, angles_enabled: bool, force_enabled: bool) -> dict: ...


class RequestError(ValueError):
    """A rejected browser operation, with a short user-visible reason."""


@dataclass
class Sample:
    payload: dict
    received_at: float


@dataclass
class Device:
    name: str
    client: CommandClient
    epoch: str = field(default_factory=lambda: secrets.token_hex(12))
    generation: str | None = None
    capabilities: dict | None = None
    connection: dict = field(default_factory=dict)
    diagnostics: dict = field(default_factory=dict)
    samples: dict[str, Sample] = field(default_factory=dict)
    history: deque = field(default_factory=lambda: deque(maxlen=HISTORY_SIZE))
    statuses: deque = field(default_factory=lambda: deque(maxlen=64))
    history_overwritten: int = 0
    paused: bool = False
    owner: str | None = None
    lease_until: float = 0.0
    last_edit_at: float = -math.inf
    target: list[float] | None = None
    present: bool = True
    last_publication: str | None = None
    angles_before_polling: Sample | None = None
    control_lock: object = field(default_factory=threading.Lock)


class StateStore:
    """One registry keyed by backend endpoint, never by a model alias alone."""

    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self.lock = threading.RLock()
        self.devices: dict[str, Device] = {}
        self.sessions: dict[str, int] = {}
        self.clock = clock
        self.runtime = {"backend": "unknown", "state": "starting", "diagnostics": []}

    def runtime_state(self, **values):
        with self.lock:
            self.runtime.update(copy.deepcopy(values))

    def runtime_snapshot(self):
        with self.lock:
            return copy.deepcopy(self.runtime)

    def add(self, name: str, client: CommandClient) -> Device:
        with self.lock:
            if name in self.devices or len(self.devices) >= MAX_DEVICES:
                raise RequestError("设备路径重复或已达设备数量上限")
            device = Device(name, client)
            self.devices[name] = device
            return device

    def remove(self, name: str) -> None:
        with self.lock:
            self.devices.pop(name, None)

    def open_session(self) -> str:
        with self.lock:
            if len(self.sessions) >= MAX_SESSIONS:
                raise RequestError("已达浏览器连接上限")
            key = secrets.token_urlsafe(24)
            self.sessions[key] = 0
            return key

    def close_session(self, key: str) -> None:
        with self.lock:
            self.sessions.pop(key, None)
            for device in self.devices.values():
                if device.owner == key:
                    self._release(device)

    @staticmethod
    def _release(device: Device) -> None:
        device.owner = None
        device.lease_until = 0.0
        device.target = None

    def invalidate(self, device: Device) -> None:
        """Invalidate browser edits on restart, reconnect, or identity change."""
        device.epoch = secrets.token_hex(12)
        device.samples.clear()
        device.history.clear()
        device.statuses.clear()
        device.generation = None
        device.last_publication = None
        self._release(device)

    def capabilities(self, name: str, value: dict) -> None:
        with self.lock:
            device = self.devices[name]
            if device.capabilities == value:
                return
            if device.capabilities is not None:
                self.invalidate(device)
            # The publication path retains read-only references between ticks.
            # Own this value and replace it only when its content changes.
            device.capabilities = copy.deepcopy(value)

    def update(self, name: str, stream: str, payload: dict) -> None:
        """Retain one immutable sample per stream and distinct angle history."""
        observed_at = self.clock()
        self._update_owned(
            name, stream, copy.deepcopy(payload), observed_at=observed_at
        )

    def _update_owned(
        self, name: str, stream: str, payload: dict, *, observed_at: float | None = None
    ) -> None:
        """Internal ownership transfer; the producer must not retain mutations."""
        observed_at = self.clock() if observed_at is None else observed_at
        with self.lock:
            device = self.devices[name]
            meta = payload.get("meta", {})
            age = meta.get("age_s")
            if isinstance(age, (int, float)) and math.isfinite(age):
                # Include conversion and lock contention before ownership transfer.
                meta["age_s"] = max(0.0, age) + max(0.0, self.clock() - observed_at)
            generation = str(meta.get("connection_generation", "0"))
            if meta.get("valid"):
                if device.generation is not None and generation != device.generation:
                    if int(generation) < int(device.generation):
                        return
                    self.invalidate(device)
                device.generation = generation
            elif device.generation is not None and generation != device.generation:
                return
            previous = device.samples.get(stream)
            old_meta = previous.payload.get("meta", {}) if previous else {}
            if (
                previous
                and generation == str(old_meta.get("connection_generation"))
                and int(meta.get("sequence", "0")) < int(old_meta.get("sequence", "0"))
            ):
                return
            if previous and (
                old_meta.get("sequence"),
                old_meta.get("connection_generation"),
            ) == (meta.get("sequence"), meta.get("connection_generation")):
                # Preserve elapsed age without adding it twice when a driver
                # republishes the same sample with an already increasing age.
                age = meta.get("age_s", math.inf)
                age = (
                    age
                    if isinstance(age, (int, float)) and math.isfinite(age)
                    else math.inf
                )
                elapsed_age = self._age(previous)
                previous.payload = payload
                previous.payload["meta"]["age_s"] = max(age, elapsed_age)
                previous.received_at = self.clock()
                return
            now = self.clock()
            device.samples[stream] = Sample(payload, now)
            if (
                stream == "angles"
                and meta.get("valid")
                and meta.get("origin") in DEVICE_ORIGINS
            ):
                if len(device.history) == HISTORY_SIZE:
                    device.history_overwritten += 1
                device.history.append(
                    {"meta": copy.deepcopy(meta), "raw": payload.get("raw", [])[:]}
                )

    def command_status(self, name: str, statuses: list[dict]) -> None:
        with self.lock:
            device = self.devices.get(name)
            if device is None:
                return
            for status in statuses:
                if str(status.get("client_id")) == str(device.client.client_id):
                    # ROS batches carry real intermediate transitions even
                    # when the publisher coalesces several handle changes.
                    events = []
                    for transition in status.get("transitions", []):
                        event = {**status, **transition}
                        event.pop("transitions", None)
                        if event["stage"] != 4:
                            event["error_code"] = event["error_message"] = ""
                        events.append(event)
                    events.append(status)
                    for event in events:
                        key = (event["user_sequence"], event["stage"])
                        if not any(
                            (item["user_sequence"], item["stage"]) == key
                            for item in device.statuses
                        ):
                            device.statuses.append(copy.deepcopy(event))
                            if str(
                                event["user_sequence"]
                            ) == device.last_publication and event["stage"] in (4, 5):
                                self._release(device)

    def _age(self, sample: Sample) -> float:
        age = sample.payload.get("meta", {}).get("age_s", math.inf)
        if not isinstance(age, (int, float)) or not math.isfinite(age):
            return math.inf
        return max(0.0, age) + max(0.0, self.clock() - sample.received_at)

    def _ready(self, device: Device, backend_ready: bool | None = None) -> bool:
        capability = device.capabilities or {}
        sample = device.samples.get("angles")
        policy = next(
            (t for t in capability.get("telemetry", []) if t["semantic"] == "angles"),
            {},
        )
        maximum_age = policy.get("stale_after_s", FEEDBACK_MAX_AGE_S)
        if not isinstance(maximum_age, (int, float)) or maximum_age <= 0:
            maximum_age = FEEDBACK_MAX_AGE_S
        maximum_age = min(maximum_age, FEEDBACK_MAX_AGE_S)
        if (
            not device.present
            or device.connection.get("angles_hz") == 0
            or device.connection.get("polling_uncertain", False)
            or not capability.get("identity", {}).get("verified")
            or sample is None
            or sample is device.angles_before_polling
            or self._age(sample) > maximum_age
        ):
            return False
        meta = sample.payload.get("meta", {})
        raw = sample.payload.get("raw", [])
        joints = capability.get("joints", [])
        command = next(
            (c for c in capability.get("commands", []) if c["semantic"] == "angles"),
            None,
        )
        names = [j["name"] for j in joints]
        return bool(
            meta.get("valid")
            and not meta.get("stale")
            and meta.get("origin") in DEVICE_ORIGINS
            and meta.get("within_declared_range")
            and len(raw) == len(joints) > 0
            and all(isinstance(v, (float, int)) and math.isfinite(v) for v in raw)
            and sample.payload.get("joint_names") == names
            and command
            and command.get("channel_names") == names
            and len(command.get("raw_ranges", [])) == len(joints)
            and (device.client.is_ready() if backend_ready is None else backend_ready)
        )

    def _view(
        self,
        device: Device,
        session: str | None,
        detailed: bool,
        backend_ready: bool | None = None,
    ) -> dict:
        if device.owner and self.clock() >= device.lease_until:
            self._release(device)
        ready = self._ready(device, backend_ready)
        if not ready:
            self._release(device)
        streams = {}
        telemetry = (device.capabilities or {}).get("telemetry", [])
        if detailed:
            policies = {item["semantic"]: item for item in telemetry}
            for name, sample in device.samples.items():
                age = self._age(sample)
                policy = policies.get(name, policies.get("force", {}))
                limit = policy.get("stale_after_s", FEEDBACK_MAX_AGE_S)
                if not isinstance(limit, (int, float)) or limit <= 0:
                    limit = FEEDBACK_MAX_AGE_S
                query_disabled = (
                    device.connection.get("angles_hz") == 0
                    if name == "angles"
                    else device.connection.get("force_hz") == 0
                    and not any(
                        isinstance(value, (int, float)) and value > 0
                        for key, value in device.connection.items()
                        if key.startswith("force_")
                        and key.endswith("_hz")
                        and key != "force_resume_hz"
                    )
                    if name in ("force", "tactile", "tactile_sensors")
                    or name.startswith("force_")
                    else False
                )
                streams[name] = {
                    "query_disabled": query_disabled,
                    "data": sample.payload,
                    "age_s": age if math.isfinite(age) else None,
                    "stale": bool(
                        query_disabled
                        or (
                            name == "angles"
                            and device.connection.get("polling_uncertain", False)
                        )
                        or (name == "angles" and sample is device.angles_before_polling)
                        or sample.payload.get("meta", {}).get("stale")
                        or age > limit
                    ),
                }
        return {
            "id": device.name,
            "epoch": device.epoch,
            "generation": device.generation,
            "capabilities": device.capabilities,
            "connection": device.connection,
            "diagnostics": {
                **device.diagnostics,
                "age_s": max(
                    0,
                    self.clock() - device.diagnostics.get("received_at", self.clock()),
                ),
            }
            if detailed
            else {},
            "ready": ready,
            "paused": device.paused,
            "busy": device.owner is not None and device.owner != session,
            "target": device.target if device.owner == session else None,
            "streams": streams,
            "history": list(device.history) if detailed else [],
            "history_overwritten": device.history_overwritten,
            "statuses": list(device.statuses) if detailed else [],
        }

    def snapshot(self, session: str) -> list[dict]:
        """Independent full snapshot, retained for non-WebSocket consumers."""
        with self.lock:
            return copy.deepcopy(
                [self._view(device, session, True) for device in self.devices.values()]
            )

    def _capture_publication(self, details: set[str]) -> tuple[list[dict], dict, dict]:
        """Capture once per display tick, not once per browser.

        Payloads/capabilities/history/status entries are owned, replaced rather
        than edited, and are read-only to the internal encoder. Mutable connection
        and target values are copied under the lock. Never expose this capture
        directly to a caller or serialize its private controls into shared data.
        The public snapshot() still provides an independently mutable deep copy.
        """
        with self.lock:
            endpoints = [(device, device.epoch) for device in self.devices.values()]
        readiness = {}
        for device, epoch in endpoints:
            try:
                readiness[id(device)] = (epoch, bool(device.client.is_ready()))
            except RuntimeError:
                readiness[id(device)] = (epoch, False)
        with self.lock:
            devices, controls = [], {}
            for device in self.devices.values():
                observed_epoch, ready = readiness.get(id(device), (None, False))
                view = self._view(
                    device,
                    None,
                    device.name in details,
                    ready and observed_epoch == device.epoch,
                )
                view.pop("busy")
                view.pop("target")
                view["connection"] = copy.deepcopy(device.connection)
                devices.append(view)
                controls[device.name] = (
                    device.owner,
                    list(device.target) if device.target is not None else None,
                )
            return devices, controls, copy.deepcopy(self.runtime)

    def _polling_operation(self, device, session, request):
        angles, force = request.get("angles_enabled"), request.get("force_enabled")
        if type(angles) is not bool or type(force) is not bool:
            raise RequestError("查询开关必须是布尔值")
        with self.lock:
            if (
                self.devices.get(device.name) is not device
                or device.epoch != request.get("epoch")
                or session not in self.sessions
            ):
                raise RequestError("设备连接或会话已变化")
            if not device.present or not device.connection.get("polling_configurable"):
                raise RequestError("设备查询设置尚未就绪")
            if device.owner and self.clock() >= device.lease_until:
                self._release(device)
            if device.owner not in (None, session):
                raise RequestError("另一浏览器正在控制该设备")
            epoch = device.epoch
        rates = {}
        for key in ("angles_hz", "force_hz"):
            if key in request:
                value = request[key]
                if (
                    type(value) not in (int, float)
                    or not math.isfinite(value)
                    or not 0 <= value <= 1000
                ):
                    raise RequestError("查询频率必须在 0–1000 Hz 内，0 表示关闭")
                rates[key] = float(value)
                if (value > 0) != (angles if key == "angles_hz" else force):
                    raise RequestError("查询开关与频率不一致；0 表示关闭")
        try:
            values = device.client.set_polling(angles, force, **rates)
        except (RuntimeError, ValueError) as error:
            with self.lock:
                if self.devices.get(device.name) is device and device.epoch == epoch:
                    device.connection = {**device.connection, "polling_uncertain": True}
                    device.angles_before_polling = device.samples.get("angles")
                    device.epoch = secrets.token_hex(12)
                    self._release(device)
            raise RequestError(str(error)) from error
        with self.lock:
            if self.devices.get(device.name) is not device or device.epoch != epoch:
                raise RequestError("查询设置期间连接变化，请核对状态；不自动重试")
            device.angles_before_polling = device.samples.get("angles")
            device.connection = {
                **device.connection,
                **values,
                "polling_uncertain": False,
            }
            device.epoch = secrets.token_hex(12)
            self._release(device)
        return {"action": "polling", **values}

    def _device_operation(self, device, session, request):
        action = request["action"]
        with self.lock:
            if (
                self.devices.get(device.name) is not device
                or device.epoch != request.get("epoch")
                or session not in self.sessions
            ):
                raise RequestError("设备连接或会话已变化")
            caps = device.capabilities or {}
            if (
                not device.present
                or not caps.get("identity", {}).get("verified")
                or not caps.get("operations", {}).get(action, False)
            ):
                raise RequestError("设备尚未就绪或不支持该操作")
            if device.owner and self.clock() >= device.lease_until:
                self._release(device)
            if device.owner not in (None, session):
                raise RequestError("另一浏览器正在控制该设备")
            # Never replay an old target after a power-state operation. A disable
            # request pauses even if delivery later fails; resume stays explicit.
            self._release(device)
            if action == "disable":
                device.paused = True
            device.epoch = secrets.token_hex(12)
            epoch = device.epoch
        try:
            result = device.client.operate(action)
        except (RuntimeError, ValueError) as error:
            raise RequestError(str(error)) from error
        with self.lock:
            if self.devices.get(device.name) is not device or device.epoch != epoch:
                raise RequestError("操作期间连接变化，请核对状态；不会自动重发")
        return {
            "action": action,
            "client_id": str(result.client_id),
            "user_sequence": str(result.user_sequence),
        }

    def operate(self, session: str, request: dict[str, Any]) -> dict:
        """Publish at most once for an explicit edit; reject stale/replayed edits."""
        with self.lock:
            if session not in self.sessions:
                raise RequestError("浏览器会话已失效")
            request_id = request.get("request_id")
            if (
                type(request_id) is not int
                or not self.sessions[session] < request_id <= 2**53 - 1
            ):
                raise RequestError("请求序号已使用或无效")
            self.sessions[session] = request_id
            device = self.devices.get(request.get("device"))
            if device is None or request.get("epoch") != device.epoch:
                raise RequestError("设备连接已变化，请等待新状态后重新操作")
            if not device.control_lock.acquire(blocking=False):
                raise RequestError("设备执行通道忙，请等待上次操作完成")
        try:
            if request.get("action") == "can_configuration":
                operation = request.get("operation")
                mode, brs, save = (
                    request.get("mode", ""),
                    request.get("brs", False),
                    request.get("save", False),
                )
                serial = request.get("serial_number", "")
                if (
                    operation not in ("read", "mode", "brs", "save")
                    or type(brs) is not bool
                    or type(save) is not bool
                    or not isinstance(serial, str)
                    or mode not in ("", "can", "can_fd")
                ):
                    raise RequestError("无效的通信配置")
                with self.lock:
                    if not device.present or (
                        operation != "read"
                        and device.owner not in (None, session)
                        and self.clock() < device.lease_until
                    ):
                        raise RequestError("设备离线或被其他会话占用")
                return {
                    "action": "can_configuration",
                    "can": device.client.configure_can(
                        operation, mode, brs, save, serial
                    ),
                }
            if request.get("action") in ("enable", "disable"):
                return self._device_operation(device, session, request)
            if request.get("action") == "polling":
                return self._polling_operation(device, session, request)
            # Never wait for a backend while holding the registry lock.
            try:
                backend_ready = (
                    device.client.is_ready()
                    if request.get("action") == "angle"
                    else False
                )
            except RuntimeError as error:
                raise RequestError(str(error)) from error
            with self.lock:
                if (
                    self.devices.get(device.name) is not device
                    or request.get("epoch") != device.epoch
                    or session not in self.sessions
                ):
                    raise RequestError("设备连接或浏览器会话已变化")
                action = request.get("action")
                if action == "pause":
                    device.paused = True
                    device.epoch = secrets.token_hex(12)
                    self._release(device)
                    return {"action": action}
                if action == "release":
                    if device.owner == session:
                        self._release(device)
                    return {"action": action}
                if device.owner and self.clock() >= device.lease_until:
                    self._release(device)
                if device.owner not in (None, session):
                    raise RequestError("另一浏览器正在控制该设备")
                if action == "resume":
                    device.paused = False
                    device.epoch = secrets.token_hex(12)
                    self._release(device)
                    return {"action": action}
                if action != "angle":
                    raise RequestError("不支持的操作")
                if device.paused or not self._ready(device, backend_ready):
                    raise RequestError("发送已暂停，或尚无有效的设备角度反馈")
                if self.clock() - device.last_edit_at < 0.04:
                    raise RequestError("编辑过快，请稍后重新操作")
                if request.get("generation") != device.generation:
                    raise RequestError("设备连接代次已变化")
                index, value = request.get("index"), request.get("value")
                joints = device.capabilities["joints"]
                if type(index) is not int or not 0 <= index < len(joints):
                    raise RequestError("控制通道无效")
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise RequestError("目标必须是有限数值")
                raw_range = joints[index]["raw_angle_range"]
                if not raw_range["minimum"] <= value <= raw_range["maximum"]:
                    raise RequestError("目标超出设备声明范围")
                if raw_range["integer_only"] and not float(value).is_integer():
                    raise RequestError("该通道需要整数原始值")
                # Reuse accepted targets during one live lease; unsent UI edits
                # never enter this vector. A new lease starts from fresh feedback.
                baseline = device.target if device.owner == session else None
                target = list(baseline or device.samples["angles"].payload["raw"])
                target[index] = float(value)
                epoch = device.epoch
            try:
                publication = device.client.set_angles(target)
            except (RuntimeError, ValueError) as error:
                with self.lock:
                    if device.epoch == epoch:
                        self._release(device)
                raise RequestError(str(error)) from error
            with self.lock:
                # A started send cannot be retracted. Never restore its lease or
                # baseline after reconnect, invalidation, removal or disconnect.
                if (
                    self.devices.get(device.name) is not device
                    or device.epoch != epoch
                    or session not in self.sessions
                ):
                    raise RequestError(
                        "发送期间连接或会话已变化；操作不自动重发，请核对反馈"
                    )
                device.owner = session
                device.lease_until = self.clock() + LEASE_S
                device.last_edit_at = self.clock()
                device.target = target
                device.last_publication = str(publication.user_sequence)
                if not self._ready(device, backend_ready) or any(
                    str(item["user_sequence"]) == device.last_publication
                    and item["stage"] in (4, 5)
                    for item in device.statuses
                ):
                    self._release(device)
                return {
                    "action": action,
                    "client_id": str(publication.client_id),
                    "user_sequence": str(publication.user_sequence),
                    "values": target,
                }
        finally:
            device.control_lock.release()
