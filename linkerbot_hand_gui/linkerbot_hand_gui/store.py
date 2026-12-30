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

from .polling import (
    RATE_STREAMS,
    check_channels,
    check_force_rates,
    checked_rates,
    mark_resumed_samples,
    query_disabled,
)
from .poses import pose_unavailable, pose_values

HISTORY_SIZE = 240
MAX_DEVICES = 32
MAX_SESSIONS = 16
LEASE_S = 3.0
FEEDBACK_MAX_AGE_S = 2.0
RAW_COMMANDS = ("speeds", "current_limits", "torques_limits", "torques")


def _first_sensor_layout(previous: dict, current: dict) -> bool:
    """The first descriptor read can publish metadata before its service reply."""
    if (
        not previous.get("verified")
        or previous.get("connection_generation") is None
        or previous.get("tactile_state") != "undiscovered"
        or previous.get("sensors")
        or current.get("tactile_state") not in ("available", "absent", "unsupported")
    ):
        return False
    return current == {
        **previous,
        "sensors": current.get("sensors"),
        "tactile_state": current["tactile_state"],
    }


def _validated_raw(values, ranges):
    if not ranges or not isinstance(values, list) or len(values) != len(ranges):
        raise RequestError("原值数量与设备声明的通道数不一致")
    raw = []
    for index, (value, bounds) in enumerate(zip(values, ranges, strict=True), 1):
        if (
            type(value) not in (int, float)
            or not bounds["minimum"] <= value <= bounds["maximum"]
            or not math.isfinite(value)
            or (bounds["integer_only"] and not float(value).is_integer())
        ):
            raise RequestError(f"第 {index} 个通道的原值无效或超出设备范围")
        raw.append(float(value))
    return raw


class CommandClient(Protocol):
    client_id: int

    def is_ready(self, semantic: str = "angles") -> bool: ...

    def set_angles(self, values): ...

    def force_set_angles(self, values): ...

    def request_service(self, name: str, values=None) -> dict: ...

    def operate(self, action: str): ...

    def set_polling(
        self, angles_enabled: bool | None, force_enabled: bool | None, **rates
    ) -> dict: ...

    def set_angle_echo(self, enabled: bool | None, lease: str = "") -> dict: ...


class RequestError(ValueError):
    """A rejected browser operation, with a short user-visible reason."""


@dataclass
class Sample:
    payload: dict
    received_at: float
    initial_age_s: float = 0.0
    identity_generation: str | None = None


@dataclass
class Device:
    name: str
    client: CommandClient
    epoch: str = field(default_factory=lambda: secrets.token_hex(12))
    generation: str | None = None
    identity_generation: str | None = None
    description: dict | None = None
    interfaces: dict = field(default_factory=dict)
    connection: dict = field(default_factory=dict)
    diagnostics: dict = field(default_factory=dict)
    faults: dict = field(default_factory=dict)
    samples: dict[str, Sample] = field(default_factory=dict)
    history: deque = field(default_factory=lambda: deque(maxlen=HISTORY_SIZE))
    statuses: deque = field(default_factory=lambda: deque(maxlen=64))
    history_overwritten: int = 0
    paused: bool = False
    # The owner retains its last accepted target. Only the lease expires;
    # another browser may then take over without inheriting that target.
    owner: str | None = None
    lease_until: float = 0.0
    echo_lease: str = ""
    echo_start_id: int = 0
    target: list[float] | None = None
    initial_angles: list[float] | None = None
    # A stopped stream remains visible as history, not as an edit baseline
    # after control is released, paused, or a submit may have moved the hand.
    needs_angle_read: bool = False
    present: bool = True
    last_publication: str | None = None
    angles_before_polling: Sample | None = None
    samples_before_polling: dict[str, Sample] = field(default_factory=dict)
    control_lock: object = field(default_factory=threading.Lock)


def _angles_stopped(device: Device) -> bool:
    rate = device.connection.get("angles_hz")
    return type(rate) in (int, float) and rate == 0


def _angle_target(
    device: Device, session: str, request: dict, measured=None
) -> list[float] | None:
    joints = device.description["joints"]
    if "pose" in request:
        if any(key in request for key in ("index", "value", "values")):
            raise RequestError("整手预设不能同时指定其他角度")
        try:
            values = pose_values(device.description, request["pose"])
        except ValueError as error:
            raise RequestError(str(error)) from error
        return _validated_raw(values, [joint["raw_angle_range"] for joint in joints])

    index, value = request.get("index"), request.get("value")
    if type(index) is not int or not 0 <= index < len(joints):
        raise RequestError("控制通道无效")
    if type(value) not in (int, float) or (
        type(value) is float and not math.isfinite(value)
    ):
        raise RequestError("目标必须是有限数值")
    raw_range = joints[index]["raw_angle_range"]
    if not raw_range["minimum"] <= value <= raw_range["maximum"]:
        raise RequestError("目标超出设备声明范围")
    if raw_range["integer_only"] and not float(value).is_integer():
        raise RequestError("该通道需要整数原始值")
    # One edit publishes a complete hand. Never zero-fill missing joints or
    # borrow another browser's command as the starting posture.
    baseline = measured
    if baseline is None and device.owner == session:
        baseline = device.target
    if baseline is None and _angles_stopped(device) and device.needs_angle_read:
        if "get_angles" not in device.interfaces.get("services", ()):
            raise RequestError("旧角度不能用于单轴控制，请先开启角度查询")
        return None
    if baseline is None:
        sample = device.samples.get("angles")
        baseline = sample.payload.get("raw") if sample else device.initial_angles
        if baseline is None:
            hint = "请先开启角度查询"
            if not pose_unavailable(device.description):
                hint += "或选择整手预设"
            raise RequestError(f"尚无完整角度，{hint}")
    target = _validated_raw(baseline, [joint["raw_angle_range"] for joint in joints])
    target[index] = float(value)
    return target


class StateStore:
    """One registry keyed by backend endpoint, never by a model alias alone."""

    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self.lock = threading.RLock()
        self.devices: dict[str, Device] = {}
        self.sessions: dict[str, int] = {}
        # Older tabs sent the same enabled=true on start and every heartbeat.
        # Do not reinterpret that heartbeat as a start after device replacement.
        self._legacy_echo: set[str] = set()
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
            self._legacy_echo.discard(key)
            for device in self.devices.values():
                if device.owner == key:
                    self._release(device)

    @staticmethod
    def _release(device: Device) -> None:
        if device.owner is not None or device.paused:
            device.needs_angle_read = True
        device.owner = None
        device.lease_until = 0.0
        device.echo_lease = ""
        device.echo_start_id = 0
        device.target = None

    def _lease_owner(self, device: Device) -> str | None:
        return device.owner if self.clock() < device.lease_until else None

    def invalidate(self, device: Device, *, preserve_identity: bool = False) -> None:
        """Invalidate browser edits on restart, reconnect, or identity change."""
        info = device.samples.get("device_info") if preserve_identity else None
        device.epoch = secrets.token_hex(12)
        device.samples.clear()
        device.initial_angles = None
        device.angles_before_polling = None
        device.samples_before_polling.clear()
        if info is not None:
            device.samples["device_info"] = info
        device.history.clear()
        device.statuses.clear()
        device.interfaces = {}
        device.diagnostics.clear()
        device.faults.clear()
        device.generation = None
        device.last_publication = None
        self._release(device)
        device.needs_angle_read = False

    def description(self, name: str, value: dict) -> None:
        with self.lock:
            device = self.devices[name]
            if device.description == value:
                return
            # Discovery only fills an empty sensor layout. Keep the session
            # (including the pending query) when all control metadata matches.
            if device.description is not None and not _first_sensor_layout(
                device.description, value
            ):
                previous_info = device.samples.get("device_info")
                self.invalidate(
                    device,
                    preserve_identity=previous_info is not None
                    and str(
                        previous_info.identity_generation
                        or previous_info.payload.get("meta", {}).get(
                            "connection_generation"
                        )
                    )
                    == str(value.get("connection_generation")),
                )
            # The publication path retains read-only references between ticks.
            # Own this value and replace it only when its content changes.
            device.description = copy.deepcopy(value)

    def static_identity(self, name, payload, *, generation=None, initial_only=False):
        with self.lock:
            device = self.devices[name]
            current = (device.description or {}).get("connection_generation")
            if current is None or (
                generation is not None and str(current) != str(generation)
            ):
                return
            if initial_only and (
                device.identity_generation is not None
                and device.identity_generation != str(current)
            ):
                return
            device.identity_generation = str(current)
            device.samples["device_info"] = Sample(
                payload, self.clock(), identity_generation=str(current)
            )

    def seed_angles(self, name: str, epoch: str, generation: str, raw: list) -> None:
        """A one-shot read may seed manual control, never live telemetry."""
        with self.lock:
            device = self.devices.get(name)
            if (
                device is None
                or device.epoch != epoch
                or not device.present
                or not device.description
                or not device.description.get("verified")
                or device.description.get("connection_generation") != generation
                or device.generation not in (None, generation)
                or "angles" in device.samples
                or device.initial_angles is not None
            ):
                return
            ranges = [j["raw_angle_range"] for j in device.description["joints"]]
            device.initial_angles = _validated_raw(raw, ranges)
            device.generation = generation

    def update(self, name: str, stream: str, payload: dict) -> None:
        """Retain one immutable sample per stream and distinct angle history."""
        observed_at = self.clock()
        self._update_owned(
            name, stream, copy.deepcopy(payload), observed_at=observed_at
        )

    def _update_owned(
        self,
        name: str,
        stream: str,
        payload: dict,
        *,
        observed_at: float | None = None,
        initial_age_s: float = 0.0,
    ) -> None:
        """Internal ownership transfer; the producer must not retain mutations."""
        observed_at = self.clock() if observed_at is None else observed_at
        with self.lock:
            device = self.devices[name]
            meta = payload.get("meta", {})
            generation = str(meta.get("connection_generation", "0"))
            if int(meta.get("sequence", "0")) <= 0:
                return
            expected = (device.description or {}).get("connection_generation")
            # Identity can arrive before the new description on another DDS
            # topic. Keep its latest cache, but expose only matching generations.
            if (
                expected is not None
                and generation != str(expected)
                and (stream != "device_info" or int(generation) < int(expected))
            ):
                return
            if device.generation is not None and generation != device.generation:
                if int(generation) < int(device.generation):
                    return
                self.invalidate(device)
            device.generation = generation
            previous = device.samples.get(stream)
            old_meta = previous.payload.get("meta", {}) if previous else {}
            if (
                previous
                and generation == str(old_meta.get("connection_generation"))
                and int(meta.get("sequence", "0")) < int(old_meta.get("sequence", "0"))
            ):
                return
            if previous and old_meta.get("collected_at") and meta.get("collected_at"):
                old_stamp = old_meta["collected_at"]
                stamp = meta["collected_at"]
                if (stamp["sec"], stamp["nanosec"]) < (
                    old_stamp["sec"],
                    old_stamp["nanosec"],
                ):
                    self.invalidate(device, preserve_identity=True)
                    device.generation = generation
                    previous = None
            if previous and (
                old_meta.get("sequence"),
                old_meta.get("connection_generation"),
            ) == (meta.get("sequence"), meta.get("connection_generation")):
                # Re-publishing a cache entry is not a new acquisition.
                return
            now = self.clock()
            device.samples[stream] = Sample(
                payload, now, initial_age_s + max(0.0, now - observed_at)
            )
            if stream == "angles":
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
        age = getattr(sample, "initial_age_s", 0.0)
        if not isinstance(age, (int, float)) or not math.isfinite(age):
            return math.inf
        return max(0.0, age) + max(0.0, self.clock() - sample.received_at)

    def _command_ready(self, device: Device, backend_ready: bool) -> bool:
        description = device.description or {}
        generation = description.get("connection_generation")
        return bool(
            device.present
            and description.get("verified")
            and description.get("joints")
            and not device.connection.get("polling_uncertain")
            and (generation is None or device.generation in (None, str(generation)))
            and backend_ready
        )

    def _feedback_ready(self, device: Device) -> bool:
        description = device.description or {}
        sample = device.samples.get("angles")
        policy = next(
            (t for t in description.get("streams", []) if t["semantic"] == "angles"),
            {},
        )
        maximum_age = policy.get("stale_after_s", FEEDBACK_MAX_AGE_S)
        if not isinstance(maximum_age, (int, float)) or maximum_age <= 0:
            maximum_age = FEEDBACK_MAX_AGE_S
        maximum_age = min(maximum_age, FEEDBACK_MAX_AGE_S)
        if (
            _angles_stopped(device)
            or sample is None
            or sample is device.angles_before_polling
            or self._age(sample) > maximum_age
        ):
            return False
        meta = sample.payload.get("meta", {})
        raw = sample.payload.get("raw", [])
        joints = description.get("joints", [])
        return bool(
            int(meta.get("sequence", "0")) > 0
            and len(raw) == len(joints) > 0
            and all(type(v) in (float, int) and math.isfinite(v) for v in raw)
            and all(
                joint["raw_angle_range"]["minimum"]
                <= value
                <= joint["raw_angle_range"]["maximum"]
                for joint, value in zip(joints, raw, strict=True)
            )
        )

    def _manual_ready(self, device: Device, backend_ready: bool) -> bool:
        return self._command_ready(device, backend_ready) and (
            _angles_stopped(device) or self._feedback_ready(device)
        )

    def _view(
        self,
        device: Device,
        detailed: bool,
        backend_ready: bool,
        readiness_current: bool = True,
    ) -> dict:
        command_ready = readiness_current and self._command_ready(device, backend_ready)
        ready = command_ready and self._feedback_ready(device)
        if (
            readiness_current
            and not command_ready
            and not device.connection.get("angle_echo_test")
        ):
            self._release(device)
        streams = {}
        telemetry = (device.description or {}).get("streams", [])
        if detailed:
            policies = {item["semantic"]: item for item in telemetry}
            for name, sample in device.samples.items():
                if name == "device_info":
                    continue
                age = self._age(sample)
                semantic = "angles" if name == "joint_states" else name
                policy = policies.get(semantic, {})
                if not policy and name.startswith(("force_", "tactile")):
                    policy = policies.get("force", {})
                limit = policy.get("stale_after_s", FEEDBACK_MAX_AGE_S)
                if not isinstance(limit, (int, float)) or limit <= 0:
                    limit = FEEDBACK_MAX_AGE_S
                disabled = query_disabled(
                    name, device.connection, device.description or {}
                )
                polled = semantic in RATE_STREAMS.values() or name.startswith("tactile")
                streams[name] = {
                    "query_disabled": disabled,
                    "data": sample.payload,
                    "age_s": age if math.isfinite(age) else None,
                    "stale": bool(
                        disabled
                        or (
                            polled and device.connection.get("polling_uncertain", False)
                        )
                        or (name == "angles" and sample is device.angles_before_polling)
                        or sample is device.samples_before_polling.get(name)
                        or age > limit
                    ),
                }
        info = device.samples.get("device_info")
        identity = (
            info.payload
            if info is not None
            and str(
                info.identity_generation
                or info.payload.get("meta", {}).get("connection_generation")
            )
            == str((device.description or {}).get("connection_generation"))
            else None
        )
        return {
            "id": device.name,
            "epoch": device.epoch,
            "generation": device.generation,
            "description": device.description,
            "interfaces": device.interfaces or None,
            "device_info": identity,
            "connection": device.connection,
            "faults": {
                **device.faults,
                "age_s": max(
                    0.0, self.clock() - device.faults.get("received_at", self.clock())
                ),
            },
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
            "manual_ready": ready or (command_ready and _angles_stopped(device)),
            "initial_angles": device.initial_angles
            if detailed and "angles" not in device.samples
            else None,
            "paused": device.paused,
            "streams": streams,
            "history": list(device.history) if detailed else [],
            "history_overwritten": device.history_overwritten,
            "statuses": list(device.statuses) if detailed else [],
        }

    def snapshot(self, session: str) -> list[dict]:
        """Independent full snapshot, retained for non-WebSocket consumers."""
        devices, controls, _ = self._capture_publication(None)
        for view in devices:
            lease, owner, target = controls[view["id"]]
            view["busy"] = lease not in (None, session)
            view["target"] = target if owner == session else None
        return copy.deepcopy(devices)

    def _capture_publication(
        self, details: set[str] | None
    ) -> tuple[list[dict], dict, dict]:
        """Capture once per display tick, not once per browser.

        Payloads/_internal/description/history/status entries are owned, replaced rather
        than edited, and are read-only to the internal encoder. Mutable connection
        and target values are copied under the lock. Never expose this capture
        directly to a caller or serialize its private controls into shared data.
        The public snapshot() still provides an independently mutable deep copy.
        """
        with self.lock:
            endpoints = [
                (device, device.epoch, self._command_ready(device, True))
                for device in self.devices.values()
            ]
        readiness = {}
        for device, epoch, candidate in endpoints:
            try:
                readiness[id(device)] = (
                    epoch,
                    candidate and bool(device.client.is_ready()),
                )
            except RuntimeError:
                readiness[id(device)] = (epoch, False)
        with self.lock:
            devices, controls = [], {}
            for device in self.devices.values():
                observed_epoch, ready = readiness.get(id(device), (None, False))
                view = self._view(
                    device,
                    details is None or device.name in details,
                    ready,
                    readiness_current=observed_epoch == device.epoch,
                )
                view["connection"] = copy.deepcopy(device.connection)
                devices.append(view)
                controls[device.name] = (
                    self._lease_owner(device),
                    device.owner,
                    list(device.target) if device.target is not None else None,
                )
            return devices, controls, copy.deepcopy(self.runtime)

    def _polling_operation(self, device, session, request):
        angles, force = request.get("angles_enabled"), request.get("force_enabled")
        partial = "rates" in request
        if partial and any(
            k in request
            for k in ("angles_enabled", "force_enabled", "angles_hz", "force_hz")
        ):
            raise RequestError("查询频率不能同时使用独立参数和快捷开关")
        if not partial and (type(angles) is not bool or type(force) is not bool):
            raise RequestError("查询开关必须是布尔值")
        with self.lock:
            if device.connection.get("angle_echo_test"):
                raise RequestError("请先关闭当前角度收发测试，再修改查询配置")
            if (
                self.devices.get(device.name) is not device
                or device.epoch != request.get("epoch")
                or session not in self.sessions
            ):
                raise RequestError("设备连接或会话已变化")
            if not device.present or not device.connection.get("polling_configurable"):
                raise RequestError("设备查询设置尚未就绪")
            if self._lease_owner(device) not in (None, session):
                raise RequestError("另一浏览器正在控制该设备")
            epoch = device.epoch
            try:
                if partial:
                    updates = checked_rates(request["rates"], device.connection)
                    check_force_rates(updates)
                    check_channels(
                        updates,
                        device.interfaces.get("topics"),
                        device.description or {},
                        device.samples.get("device_info"),
                    )
                    rates = {"rates": updates}
                else:
                    explicit = {
                        k: request[k] for k in ("angles_hz", "force_hz") if k in request
                    }
                    rates = checked_rates(explicit, RATE_STREAMS) if explicit else {}
                    for key, rate in rates.items():
                        if (rate > 0) != (angles if key == "angles_hz" else force):
                            raise RequestError("查询开关与频率不一致；0 表示关闭")
            except ValueError as error:
                raise RequestError(str(error)) from error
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
            connection = {
                **device.connection,
                **values,
                "polling_uncertain": False,
            }
            mark_resumed_samples(device, connection)
            device.connection = connection
            device.epoch = secrets.token_hex(12)
        return {"action": "polling", **values}

    def _angle_echo_operation(self, device, session, request):
        enabled = request.get("enabled")
        if type(enabled) is not bool:
            raise RequestError("收发测试开关必须是布尔值")
        try:
            ready = enabled and device.client.is_ready()
        except RuntimeError as error:
            raise RequestError(str(error)) from error
        with self.lock:
            if (
                self.devices.get(device.name) is not device
                or device.epoch != request.get("epoch")
                or device.generation != request.get("generation")
                or session not in self.sessions
            ):
                raise RequestError("设备连接或会话已变化")
            if not device.present or not device.connection.get(
                "angle_echo_configurable"
            ):
                raise RequestError("驱动尚未就绪或未提供收发测试")
            owner = self._lease_owner(device)
            if owner not in (None, session):
                raise RequestError("另一浏览器正在控制该设备")
            legacy = "renew" not in request
            renew = request.get("renew", 0)
            if type(renew) is not int or renew < 0:
                raise RequestError("无效的收发测试租约")
            lease = device.echo_lease if device.owner == session else ""
            if legacy and session in self._legacy_echo:
                if not lease:
                    if not enabled:
                        self._legacy_echo.discard(session)
                    raise RequestError("收发测试租约已失效，请重新开启")
                if enabled:
                    renew = device.echo_start_id
            if renew and (
                not enabled
                or renew != device.echo_start_id
                or not lease
                or owner != session
                or not device.connection.get("angle_echo_test")
            ):
                raise RequestError("收发测试租约已失效，请重新开启")
            if enabled and not renew and device.connection.get("angle_echo_test"):
                raise RequestError("请先关闭当前角度收发测试")
            if enabled and (
                device.paused
                or not self._command_ready(device, ready)
                or not self._feedback_ready(device)
            ):
                raise RequestError("请先恢复发送并等待有效实测角度")
            epoch = device.epoch
            if enabled and not renew:
                lease = secrets.token_hex(16)
        try:
            values = device.client.set_angle_echo(None if renew else enabled, lease)
        except (RuntimeError, ValueError) as error:
            raise RequestError(str(error)) from error
        with self.lock:
            if (
                self.devices.get(device.name) is not device
                or device.epoch != epoch
                or session not in self.sessions
                or (
                    renew
                    and (
                        lease != device.echo_lease
                        or not device.connection.get("angle_echo_test")
                    )
                )
            ):
                # No renewal after disconnect; the driver lease stops the test.
                raise RequestError("设置期间连接或会话变化，测试将在续租超时后停止")
            if not renew:
                device.connection = {**device.connection, **values}
                self._release(device)
            if enabled:
                if legacy:
                    self._legacy_echo.add(session)
                device.echo_start_id = renew or request["request_id"]
                device.echo_lease = lease
                device.owner = session
                device.lease_until = self.clock() + 5.0
            else:
                self._legacy_echo.discard(session)
        return {"action": "angle_echo_test", **values}

    def _device_operation(self, device, session, request):
        action = request["action"]
        with self.lock:
            if (
                self.devices.get(device.name) is not device
                or device.epoch != request.get("epoch")
                or session not in self.sessions
            ):
                raise RequestError("设备连接或会话已变化")
            caps = device.description or {}
            if (
                not device.present
                or not caps.get("verified")
                or action not in caps.get("actions", [])
            ):
                raise RequestError("设备尚未就绪或不支持该操作")
            if self._lease_owner(device) not in (None, session):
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

    def _interface_operation(self, device, session, request):
        """Explicit ROS requests only. Never derive a service path from the browser."""
        name = request.get("name")
        if not isinstance(name, str):
            raise RequestError("缺少接口名称")
        topic = request["action"] == "command"
        setter = name.startswith("set_")
        values = None
        # ROS discovery can block. Revalidate the browser session, controller
        # and current writer ranges after it returns, just as for angle edits.
        try:
            ready = topic and name in RAW_COMMANDS and device.client.is_ready(name)
        except (RuntimeError, ValueError) as error:
            raise RequestError(str(error)) from error
        with self.lock:
            epoch = device.epoch
            generation = (device.description or {}).get("connection_generation")
            identity = (
                device.samples.get("device_info") if name == "get_sensor_info" else None
            )
            if (
                session not in self.sessions
                or self.devices.get(device.name) is not device
                or not device.present
                or request.get("epoch") != epoch
                or request.get("generation") != device.generation
            ):
                raise RequestError("设备连接或会话已变化")
            if device.connection.get("angle_echo_test"):
                raise RequestError("请先关闭当前角度收发测试")
            if self._lease_owner(device) not in (None, session):
                raise RequestError("另一浏览器正在控制该设备")
            if topic:
                if name not in RAW_COMMANDS or device.paused:
                    raise RequestError("不支持该命令或已暂停发送")
            elif name not in device.interfaces.get("services", ()) or not (
                name.startswith(("get_", "set_"))
                or name in ("calibrate", "save_parameters", "recover", "clear_faults")
            ):
                raise RequestError("当前设备不支持该服务")
            if topic or setter:
                ranges = device.interfaces.get("writers", {}).get(
                    name.removeprefix("set_")
                )
                values = _validated_raw(request.get("values"), ranges)
                if topic and not ready:
                    raise RequestError("命令话题尚未就绪")
            elif "values" in request:
                raise RequestError("该服务不接收原值")
            if not name.startswith("get_"):
                if name != "recover" and not (device.description or {}).get("verified"):
                    raise RequestError("设备身份尚未确认")
                self._release(device)
        try:
            if topic:
                publication = getattr(device.client, f"set_{name}")(values)
                result = {
                    "client_id": str(publication.client_id),
                    "user_sequence": str(publication.user_sequence),
                }
            else:
                result = device.client.request_service(name, values)
                if result.get("success") is False or result.get("accepted") is False:
                    raise RequestError(
                        result.get("message")
                        or result.get("error_code")
                        or "驱动拒绝请求"
                    )
        except (RuntimeError, ValueError) as error:
            raise RequestError(str(error)) from error
        with self.lock:
            # A successful recover establishes a new verified connection.
            # Its description can precede the service response on another topic.
            current = device.description or {}
            recovered = (
                name == "recover"
                and result.get("success") is True
                and current.get("verified")
                and generation is not None
                and int(current.get("connection_generation", 0)) > int(generation)
            )
            current_info = device.samples.get("device_info")
            identity_changed = identity is not None and (
                current_info is None
                or any(
                    identity.payload.get(key)
                    and identity.payload[key] != current_info.payload.get(key)
                    for key in ("serial_number", "microcontroller_uid", "product_code")
                )
            )
            if (
                self.devices.get(device.name) is not device
                or not device.present
                or identity_changed
                or (device.epoch != epoch and not recovered)
                or session not in self.sessions
            ):
                raise RequestError("操作期间设备连接发生变化，请核对结果；不自动重试")
        return {"action": request["action"], "response": result}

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
            if request.get("action") in ("service", "command"):
                return self._interface_operation(device, session, request)
            if request.get("action") == "can_configuration":
                if device.connection.get("angle_echo_test"):
                    raise RequestError("请先关闭当前角度收发测试")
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
                    or (operation == "mode" and not mode)
                    or (operation == "brs" and "brs" not in request)
                ):
                    raise RequestError("无效的通信配置")
                with self.lock:
                    if (
                        self.devices.get(device.name) is not device
                        or device.epoch != request.get("epoch")
                        or device.generation != request.get("generation")
                        or session not in self.sessions
                        or "can_configuration"
                        not in device.interfaces.get("services", ())
                    ):
                        raise RequestError("设备连接已变化或不支持 CAN 配置")
                    if not device.present or (
                        operation != "read"
                        and device.owner not in (None, session)
                        and self.clock() < device.lease_until
                    ):
                        raise RequestError("设备离线或被其他会话占用")
                    if operation != "read":
                        info = device.samples.get("device_info")
                        description = device.description or {}
                        if (
                            not description.get("verified")
                            or not serial
                            or info is None
                            or info.identity_generation
                            != description.get("connection_generation")
                            or info.payload.get("serial_number") != serial
                        ):
                            raise RequestError("设备身份或序列号不匹配，请刷新设备信息")
                        self._release(device)
                try:
                    result = device.client.configure_can(
                        operation, mode, brs, save, serial
                    )
                except RuntimeError as error:
                    raise RequestError(str(error)) from error
                with self.lock:
                    if (
                        self.devices.get(device.name) is not device
                        or not device.present
                        or device.epoch != request.get("epoch")
                        or session not in self.sessions
                    ):
                        raise RequestError(
                            "操作期间设备连接发生变化，请核对结果；不自动重试"
                        )
                return {"action": "can_configuration", "can": result}
            if request.get("action") in ("enable", "disable"):
                if device.connection.get("angle_echo_test"):
                    raise RequestError("请先关闭当前角度收发测试")
                return self._device_operation(device, session, request)
            if request.get("action") == "angle_echo_test":
                return self._angle_echo_operation(device, session, request)
            if request.get("action") == "polling":
                return self._polling_operation(device, session, request)
            # Never wait for a backend while holding the registry lock.
            try:
                backend_ready = (
                    device.client.is_ready()
                    if request.get("action") in ("angle", "force_angle")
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
                if device.connection.get("angle_echo_test") and action in (
                    "pause",
                    "angle",
                    "force_angle",
                    "resume",
                ):
                    raise RequestError("请先关闭当前角度收发测试")
                if action == "pause":
                    device.paused = True
                    device.epoch = secrets.token_hex(12)
                    self._release(device)
                    return {"action": action}
                if action == "release":
                    if device.owner == session:
                        self._release(device)
                    return {"action": action}
                if self._lease_owner(device) not in (None, session):
                    raise RequestError("另一浏览器正在控制该设备")
                if action == "resume":
                    device.paused = False
                    device.epoch = secrets.token_hex(12)
                    self._release(device)
                    return {"action": action}
                if action not in ("angle", "force_angle"):
                    raise RequestError("不支持的操作")
                if (
                    action == "force_angle"
                    and "force_set_angles" not in device.interfaces.get("services", ())
                ):
                    raise RequestError("当前设备的强制角度服务不可用")
                if device.paused or not self._manual_ready(device, backend_ready):
                    raise RequestError("发送已暂停，或尚无有效的设备角度反馈")
                if request.get("generation") != device.generation:
                    raise RequestError("设备连接代次已变化")
                target = _angle_target(device, session, request)
                epoch = device.epoch
                device.needs_angle_read = True
            if target is None:
                # This is an explicit user edit, one read only. Do not publish
                # it as a periodic sample or borrow the previous owner's pose.
                try:
                    result = device.client.request_service("get_angles")
                    backend_ready = device.client.is_ready()
                except (RuntimeError, ValueError) as error:
                    raise RequestError(str(error)) from error
                if not result.get("success") or not isinstance(result.get("raw"), list):
                    raise RequestError("未能刷新整手角度，请先开启角度查询")
                with self.lock:
                    if (
                        self.devices.get(device.name) is not device
                        or device.epoch != epoch
                        or session not in self.sessions
                        or device.generation != request.get("generation")
                        or self._lease_owner(device) not in (None, session)
                        or device.paused
                        or device.connection.get("angle_echo_test")
                        or not self._manual_ready(device, backend_ready)
                        or "get_angles" not in device.interfaces.get("services", ())
                    ):
                        raise RequestError("角度读取期间设备或控制状态已变化，未发送")
                    target = _angle_target(device, session, request, result["raw"])
                    if target is None:
                        raise RequestError("未能读取完整角度，未发送")
            try:
                publication = (
                    device.client.force_set_angles(target)
                    if action == "force_angle"
                    else device.client.set_angles(target)
                )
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
                device.target = target
                device.last_publication = str(publication.user_sequence)
                if not self._manual_ready(device, backend_ready) or any(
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
