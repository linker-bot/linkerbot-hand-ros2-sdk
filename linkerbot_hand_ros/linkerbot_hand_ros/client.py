"""Persistent typed ROS client mirroring the HandDevice 1.0 command names."""

from __future__ import annotations

import math
import secrets
import threading
import time
from collections import OrderedDict
from collections.abc import Callable, Sequence
from copy import deepcopy
from dataclasses import dataclass

from builtin_interfaces.msg import Time
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.subscription import Subscription
from rclpy.task import Future

from linkerbot_hand_msgs.msg import (
    CommandCapability,
    ForceFieldCapability,
    HandCapabilities,
    HandCommandStatus,
    HandCommandStatusBatch,
    HandJointCommand,
    HandRawCommand,
    TelemetryCapability,
)

from .driver_readiness import DriverReadiness
from .qos import COMMAND_QOS, HIGH_RATE_PUBLISHER_EVENTS, METADATA_QOS, STATUS_QOS

_RAW_COMMANDS = (
    "speeds",
    "accelerations",
    "current_limits",
    "torques_limits",
    "torques",
    "motion_times",
    "limit_compensations",
    "position_kp",
    "position_kd",
    "torque_kd",
)
_TERMINAL_STAGES = {
    HandCommandStatus.STAGE_ACKNOWLEDGED,
    HandCommandStatus.STAGE_FAILED,
    HandCommandStatus.STAGE_SUPERSEDED,
}
_UINT64_MAX = (1 << 64) - 1


@dataclass(frozen=True, slots=True)
class CommandPublication:
    """Result of publishing a target; SDK acceptance arrives on status topic."""

    client_id: int
    user_sequence: int
    publisher_stamp: Time
    semantic: str
    representation: str
    values: tuple[float, ...]


@dataclass(slots=True)
class _PendingWait:
    future: Future
    deadline: float
    semantic: str = "angles"
    user_sequence: int | None = None


class HandCommandClient:
    """Reuse typed publishers and capability-derived validation for one driver.

    Prefer the async waits inside executor callbacks. Synchronous waits require
    another free executor thread; a single-threaded callback must never block
    waiting for messages that its own executor needs to receive.

    command_semantics limits eagerly created publishers (default: all commands).
    Observers run after client cache updates, outside its lock, on the ROS callback
    thread; they must not mutate or retain mutable message references. The async
    wait timer is allocated only when an async wait is first requested.
    """

    def __init__(
        self,
        node: Node,
        driver_name: str = "/linkerbot_hand",
        *,
        status_capacity: int = 512,
        client_id: int | None = None,
        command_semantics: Sequence[str] | None = None,
        on_capabilities: Callable[[HandCapabilities], None] | None = None,
        on_status_batch: Callable[[HandCommandStatusBatch], None] | None = None,
    ) -> None:
        root = driver_name.rstrip("/")
        if not root:
            raise ValueError("driver_name must not be empty")
        if type(status_capacity) is not int or status_capacity <= 0:
            raise ValueError("status_capacity must be a positive int")
        semantics = tuple(
            ("angles", *_RAW_COMMANDS)
            if command_semantics is None
            else command_semantics
        )
        if (
            not semantics
            or len(set(semantics)) != len(semantics)
            or any(name not in ("angles", *_RAW_COMMANDS) for name in semantics)
        ):
            raise ValueError("command_semantics must contain unique supported commands")
        self._on_capabilities = on_capabilities
        self._on_status_batch = on_status_batch
        self._node = node
        self._driver_name = root
        self._status_capacity = status_capacity
        self._client_id = _resolve_client_id(client_id)
        self._condition = threading.Condition(threading.RLock())
        self._capabilities: HandCapabilities | None = None
        self._statuses: OrderedDict[int, HandCommandStatus] = OrderedDict()
        self._sequence = 0
        self._destroyed = False
        self._angle_publisher: Publisher | None = None
        self._raw_publishers: dict[str, Publisher] = {}
        self._subscriptions: list[Subscription] = []
        self._callback_group = ReentrantCallbackGroup()
        self._pending_waits: list[_PendingWait] = []
        self._wait_timer = None
        self._readiness: DriverReadiness | None = None
        try:
            if "angles" in semantics:
                self._angle_publisher = node.create_publisher(
                    HandJointCommand,
                    self._topic("command/angles"),
                    COMMAND_QOS,
                    event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
                )
            for semantic in semantics:
                if semantic == "angles":
                    continue
                self._raw_publishers[semantic] = node.create_publisher(
                    HandRawCommand,
                    self._topic(f"command/{semantic}"),
                    COMMAND_QOS,
                    event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
                )
            self._subscriptions.append(
                node.create_subscription(
                    HandCapabilities,
                    self._topic("capabilities"),
                    self._update_capabilities,
                    METADATA_QOS,
                    callback_group=self._callback_group,
                )
            )
            self._subscriptions.append(
                node.create_subscription(
                    HandCommandStatusBatch,
                    self._topic("command/status"),
                    self._update_status_batch,
                    STATUS_QOS,
                    callback_group=self._callback_group,
                )
            )
            self._readiness = DriverReadiness(node, root)
        except Exception:
            self._destroy_ros_entities()
            self._destroyed = True
            raise

    @property
    def driver_name(self) -> str:
        return self._driver_name

    @property
    def client_id(self) -> int:
        """Return this client instance's non-zero command correlation ID."""

        return self._client_id

    @property
    def model(self) -> str | None:
        with self._condition:
            return (
                None
                if self._capabilities is None
                else self._capabilities.identity.model
            )

    @property
    def joint_names(self) -> tuple[str, ...]:
        with self._condition:
            if self._capabilities is None:
                return ()
            return tuple(joint.name for joint in self._capabilities.joints)

    def telemetry_capability(self, semantic: str) -> TelemetryCapability | None:
        """Return a copy of enabled telemetry metadata, or None if unavailable.

        This reads the last capability message; it does not establish driver
        readiness or perform a device query.
        """

        with self._condition:
            self._require_alive()
            if (
                self._capabilities is None
                or semantic in self._capabilities.firmware_unsupported_telemetry
            ):
                return None
            return next(
                (
                    deepcopy(value)
                    for value in self._capabilities.telemetry
                    if value.semantic == semantic
                ),
                None,
            )

    def force_field_capability(self, name: str) -> ForceFieldCapability | None:
        """Return cached field metadata, including unknown/unsupported states.

        This performs no device I/O. Read values from state/force_<name>.
        """
        if name not in {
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
        }:
            raise ValueError(
                "force field must be fn/fns/ft/fts/fd/fds/px/xyz/xs/ys/zs/t"
            )
        with self._condition:
            self._require_alive()
            if self._capabilities is None:
                return None
            return next(
                (
                    deepcopy(value)
                    for value in self._capabilities.force_fields
                    if value.name == name
                ),
                None,
            )

    def is_ready(self, semantic: str = "angles") -> bool:
        """Require verified capabilities and fresh active state of this driver."""

        with self._condition:
            self._require_alive()
            if self._capabilities is None or not self._capabilities.identity.verified:
                return False
            capability = self._command_capability(semantic)
            if capability is None:
                return False
            return self._command_interface_active(semantic)

    def wait_until_ready(self, timeout_s: float, semantic: str = "angles") -> bool:
        """Block while a different executor thread receives metadata.

        In callbacks prefer ``wait_until_ready_async``. This synchronous method
        needs a spare MultiThreadedExecutor thread (or an externally spinning
        node when called outside callbacks). Timeout returns False.
        """

        timeout = _positive_timeout(timeout_s)
        deadline = time.monotonic() + timeout
        while not self.is_ready(semantic):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            with self._condition:
                self._condition.wait(timeout=min(remaining, 0.05))
        return True

    def wait_until_ready_async(
        self, timeout_s: float, semantic: str = "angles"
    ) -> Future:
        """Return an awaitable rclpy Future resolving to readiness or False.

        The node must be spinning. Async callbacks can await this even in a
        SingleThreadedExecutor; internal callbacks use a separate callback group.
        Cancelling the Future only cancels this wait.
        """

        return self._add_wait(timeout_s, semantic=semantic)

    def set_percent_angles(self, values: Sequence[float]) -> CommandPublication:
        """Publish strict ``0..100`` targets in capability joint order."""

        normalized = self._validate_percent_angles(values)
        sequence = self._next_sequence()
        publisher_stamp = self._publisher_stamp()
        self._require_angle_publisher().publish(
            HandJointCommand(
                client_id=self._client_id,
                user_sequence=sequence,
                publisher_stamp=publisher_stamp,
                representation=HandJointCommand.REPRESENTATION_PERCENT,
                values=normalized,
            )
        )
        return CommandPublication(
            self._client_id,
            sequence,
            publisher_stamp,
            "angles",
            "percent",
            normalized,
        )

    def set_angles(self, values: Sequence[float]) -> CommandPublication:
        """Publish exact protocol angle values in capability joint order."""

        normalized = self._validate_raw("angles", values)
        sequence = self._next_sequence()
        publisher_stamp = self._publisher_stamp()
        self._require_angle_publisher().publish(
            HandJointCommand(
                client_id=self._client_id,
                user_sequence=sequence,
                publisher_stamp=publisher_stamp,
                representation=HandJointCommand.REPRESENTATION_RAW,
                values=normalized,
            )
        )
        return CommandPublication(
            self._client_id,
            sequence,
            publisher_stamp,
            "angles",
            "raw",
            normalized,
        )

    def set_speeds(self, values: Sequence[float]) -> CommandPublication:
        return self._set_raw("speeds", values)

    def set_accelerations(self, values: Sequence[float]) -> CommandPublication:
        return self._set_raw("accelerations", values)

    def set_current_limits(self, values: Sequence[float]) -> CommandPublication:
        return self._set_raw("current_limits", values)

    def set_torques_limits(self, values: Sequence[float]) -> CommandPublication:
        return self._set_raw("torques_limits", values)

    def set_torques(self, values: Sequence[float]) -> CommandPublication:
        return self._set_raw("torques", values)

    def set_motion_times(self, values: Sequence[float]) -> CommandPublication:
        return self._set_raw("motion_times", values)

    def set_limit_compensations(self, values: Sequence[float]) -> CommandPublication:
        """Publish raw limit compensation; SDK acceptance uses the bounded FIFO.

        Publication does not imply acceptance or protocol acknowledgement.
        Use the reliable set_limit_compensations service when the caller needs
        an immediate admission result, including queue-full rejection.
        """

        return self._set_raw("limit_compensations", values)

    def set_position_kp(self, values: Sequence[float]) -> CommandPublication:
        """Publish raw position proportional gains; no physical conversion."""
        return self._set_raw("position_kp", values)

    def set_position_kd(self, values: Sequence[float]) -> CommandPublication:
        """Publish raw position derivative gains in capability channel order."""
        return self._set_raw("position_kd", values)

    def set_torque_kd(self, values: Sequence[float]) -> CommandPublication:
        """Publish raw torque derivative gains; observe status for device ACK."""
        return self._set_raw("torque_kd", values)

    def get_status(self, user_sequence: int) -> HandCommandStatus | None:
        """Return the latest cached SDK stage for one published command."""

        with self._condition:
            self._require_alive()
            return self._statuses.get(user_sequence)

    def wait_for_terminal_status(
        self,
        user_sequence: int,
        timeout_s: float,
    ) -> HandCommandStatus | None:
        """Block for protocol completion; timeout returns None.

        Requires another free executor thread, as with ``wait_until_ready``.
        Neither timeout nor completion implies mechanical target arrival, and a
        timeout does not cancel an already published command.
        """

        timeout = _positive_timeout(timeout_s)
        deadline = time.monotonic() + timeout
        with self._condition:
            while True:
                self._require_alive()
                status = self._terminal_status(user_sequence)
                if status is not None:
                    return status
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._condition.wait(timeout=remaining)

    def wait_for_terminal_status_async(
        self, user_sequence: int, timeout_s: float
    ) -> Future:
        """Return an awaitable rclpy Future yielding a terminal status or None.

        The node must be spinning. Timeout or Future cancellation only ends the
        wait; it does not cancel the command or prove mechanical target arrival.
        """

        return self._add_wait(timeout_s, user_sequence=user_sequence)

    def _terminal_status(self, user_sequence: int) -> HandCommandStatus | None:
        status = self._statuses.get(user_sequence)
        if status is not None and (
            status.stage in _TERMINAL_STAGES
            or (
                status.stage == HandCommandStatus.STAGE_DISPATCHED
                and status.ack_support == HandCommandStatus.ACK_UNSUPPORTED
            )
        ):
            return status
        return None

    def _add_wait(
        self,
        timeout_s: float,
        *,
        semantic: str = "angles",
        user_sequence: int | None = None,
    ) -> Future:
        timeout = _positive_timeout(timeout_s)
        with self._condition:
            self._require_alive()
            if self._wait_timer is None:
                self._wait_timer = self._node.create_timer(
                    0.05,
                    self._poll_waits,
                    callback_group=self._callback_group,
                    clock=Clock(clock_type=ClockType.STEADY_TIME),
                )
            future = Future(executor=self._node.executor)
            self._pending_waits.append(
                _PendingWait(
                    future, time.monotonic() + timeout, semantic, user_sequence
                )
            )
        self._poll_waits()
        return future

    def _poll_waits(self) -> None:
        completed = []
        with self._condition:
            if self._destroyed:
                return
            for wait in tuple(self._pending_waits):
                if wait.future.cancelled() or wait.future.done():
                    self._pending_waits.remove(wait)
                    continue
                result = (
                    self.is_ready(wait.semantic)
                    if wait.user_sequence is None
                    else self._terminal_status(wait.user_sequence)
                )
                if result or time.monotonic() >= wait.deadline:
                    self._pending_waits.remove(wait)
                    completed.append((wait.future, result))
        # Future callbacks can run inline when no executor is attached.
        for future, result in completed:
            if not future.cancelled():
                future.set_result(result)

    def destroy(self) -> None:
        with self._condition:
            if self._destroyed:
                return
            self._destroyed = True
            pending, self._pending_waits = self._pending_waits, []
            self._destroy_ros_entities()
            self._condition.notify_all()
        for wait in pending:
            if not wait.future.cancelled():
                wait.future.set_exception(
                    RuntimeError("hand command client has been destroyed")
                )

    def _set_raw(
        self,
        semantic: str,
        values: Sequence[float],
    ) -> CommandPublication:
        normalized = self._validate_raw(semantic, values)
        sequence = self._next_sequence()
        publisher_stamp = self._publisher_stamp()
        self._raw_publishers[semantic].publish(
            HandRawCommand(
                client_id=self._client_id,
                user_sequence=sequence,
                publisher_stamp=publisher_stamp,
                raw=normalized,
            )
        )
        return CommandPublication(
            self._client_id,
            sequence,
            publisher_stamp,
            semantic,
            "raw",
            normalized,
        )

    def _validate_percent_angles(
        self,
        values: Sequence[float],
    ) -> tuple[float, ...]:
        normalized = _finite_values(values)
        capability = self._require_command_capability("angles")
        if len(normalized) != len(capability.channel_names):
            raise ValueError("angles length does not match capability joint order")
        if any(value < 0 or value > 100 for value in normalized):
            raise ValueError("percent angles must be within 0..100")
        if any(not mapping.supported for mapping in capability.percent_mappings):
            raise ValueError("one or more angle axes lack a percent mapping")
        return normalized

    def _validate_raw(
        self,
        semantic: str,
        values: Sequence[float],
    ) -> tuple[float, ...]:
        normalized = _finite_values(values)
        capability = self._require_command_capability(semantic)
        if len(normalized) != len(capability.channel_names):
            raise ValueError(f"{semantic} length does not match capability channels")
        for value, raw_range in zip(normalized, capability.raw_ranges, strict=True):
            if raw_range.integer_only and not value.is_integer():
                raise ValueError(f"{semantic} requires integer protocol values")
            if not raw_range.minimum <= value <= raw_range.maximum:
                raise ValueError(f"{semantic} value is outside the declared range")
        return normalized

    def _next_sequence(self) -> int:
        with self._condition:
            self._require_alive()
            self._sequence += 1
            return self._sequence

    def _update_capabilities(self, message: HandCapabilities) -> None:
        with self._condition:
            self._capabilities = message
            self._condition.notify_all()
        self._poll_waits()
        if self._on_capabilities is not None:
            self._on_capabilities(message)

    def _update_status(self, message: HandCommandStatus) -> None:
        with self._condition:
            if self._store_status_locked(message):
                self._condition.notify_all()
        self._poll_waits()

    def _update_status_batch(self, message: HandCommandStatusBatch) -> None:
        with self._condition:
            changed = False
            for status in message.statuses:
                changed = self._store_status_locked(status) or changed
            if changed:
                self._condition.notify_all()
        self._poll_waits()
        if self._on_status_batch is not None:
            self._on_status_batch(message)

    def _store_status_locked(self, message: HandCommandStatus) -> bool:
        if message.client_id != self._client_id or message.user_sequence == 0:
            return False
        self._statuses[message.user_sequence] = message
        self._statuses.move_to_end(message.user_sequence)
        while len(self._statuses) > self._status_capacity:
            self._statuses.popitem(last=False)
        return True

    def _require_command_capability(self, semantic: str) -> CommandCapability:
        with self._condition:
            self._require_alive()
            if self._capabilities is None or not self._capabilities.identity.verified:
                raise RuntimeError("driver capability is not identity-verified")
            capability = self._command_capability(semantic)
            if capability is None:
                raise RuntimeError(f"driver does not declare {semantic} support")
            if not self._command_interface_active(semantic):
                raise RuntimeError(f"driver {semantic} command interface is not active")
            return capability

    def _command_interface_active(self, semantic: str) -> bool:
        return (
            self._publisher_for(semantic) is not None
            and self._readiness is not None
            and self._readiness.is_active(self._topic(f"command/{semantic}"))
        )

    def _command_capability(self, semantic: str) -> CommandCapability | None:
        if self._capabilities is None:
            return None
        return next(
            (
                capability
                for capability in self._capabilities.commands
                if capability.semantic == semantic
            ),
            None,
        )

    def _require_alive(self) -> None:
        if self._destroyed:
            raise RuntimeError("hand command client has been destroyed")

    def _require_angle_publisher(self) -> Publisher:
        self._require_alive()
        if self._angle_publisher is None:
            raise RuntimeError("angle publisher is unavailable")
        return self._angle_publisher

    def _publisher_stamp(self) -> Time:
        return self._node.get_clock().now().to_msg()

    def _publisher_for(self, semantic: str) -> Publisher | None:
        if semantic == "angles":
            return self._angle_publisher
        return self._raw_publishers.get(semantic)

    def _topic(self, suffix: str) -> str:
        return f"{self._driver_name}/{suffix}"

    def _destroy_ros_entities(self) -> None:
        if self._readiness is not None:
            self._readiness.destroy()
            self._readiness = None
        if self._wait_timer is not None:
            self._node.destroy_timer(self._wait_timer)
            self._wait_timer = None
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        for publisher in self._raw_publishers.values():
            self._node.destroy_publisher(publisher)
        if self._angle_publisher is not None:
            self._node.destroy_publisher(self._angle_publisher)
            self._angle_publisher = None
        self._subscriptions.clear()
        self._raw_publishers.clear()


def _finite_values(values: Sequence[float]) -> tuple[float, ...]:
    if isinstance(values, (str, bytes)):
        raise TypeError("values must be a numeric sequence")
    materialized = tuple(values)
    if any(isinstance(value, bool) for value in materialized):
        raise TypeError("values must not contain bool")
    try:
        normalized = tuple(float(value) for value in materialized)
    except (TypeError, ValueError) as error:
        raise TypeError("values must be a numeric sequence") from error
    if any(not math.isfinite(value) for value in normalized):
        raise ValueError("values must be finite")
    return normalized


def _positive_timeout(value: object) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value <= 0
    ):
        raise ValueError("timeout_s must be finite and positive")
    return float(value)


def _resolve_client_id(value: object) -> int:
    if value is None:
        return secrets.randbits(64) or 1
    if type(value) is not int or not 0 < value <= _UINT64_MAX:
        raise ValueError("client_id must be a non-zero uint64")
    return value


__all__ = ["CommandPublication", "HandCommandClient"]
