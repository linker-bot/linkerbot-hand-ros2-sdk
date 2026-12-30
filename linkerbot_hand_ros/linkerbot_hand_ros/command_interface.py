"""Typed ROS command subscriptions backed by non-blocking SDK setters."""

# ROS callbacks convert all SDK failures into diagnostics instead of escaping.
# ruff: noqa: BLE001

from __future__ import annotations

import math
import threading
import time
from collections import OrderedDict
from collections.abc import Callable
from contextlib import nullcontext
from dataclasses import dataclass
from typing import Any

from builtin_interfaces.msg import Time
from linkerbot_hand import CommandHandle, CommandSemantic, HandDevice, LifecycleError
from linkerbot_hand.capabilities.types import DeviceCapabilities
from rclpy.lifecycle import LifecycleNode

from linkerbot_hand_msgs.msg import (
    HandCommandStatus,
    HandCommandStatusBatch,
    HandJointCommand,
    HandRawCommand,
)

from .command_router import (
    RoutedCommand,
    route_joint_command,
    route_raw_command,
)
from .conversion import command_status_to_message
from .qos import (
    COMMAND_QOS,
    HIGH_RATE_PUBLISHER_EVENTS,
    HIGH_RATE_SUBSCRIPTION_EVENTS,
    STATUS_QOS,
)

_RAW_COMMANDS = (
    CommandSemantic.SPEEDS,
    CommandSemantic.CURRENT_LIMITS,
    CommandSemantic.TORQUES_LIMITS,
    CommandSemantic.TORQUES,
)
_STATUS_BATCH_CAPACITY = 512


@dataclass(slots=True)
class _TrackedCommand:
    client_id: int
    user_sequence: int
    publisher_stamp: Time
    driver_received_at: float
    handle: CommandHandle
    published_transition_count: int = 0


class CommandInterface:
    """Own command entities and bounded command-stage observation."""

    def __init__(
        self,
        node: LifecycleNode,
        *,
        device: Callable[[], HandDevice],
        is_active: Callable[[], bool],
        on_accepted: Callable[[], None],
        on_error: Callable[[BaseException], None],
        tracking_capacity: int = 512,
        shutdown_timeout_s: float = 2.0,
    ) -> None:
        if (
            type(tracking_capacity) is not int
            or not 0 < tracking_capacity <= _STATUS_BATCH_CAPACITY
        ):
            raise ValueError(
                f"tracking_capacity must be within 1..{_STATUS_BATCH_CAPACITY}"
            )
        if (
            isinstance(shutdown_timeout_s, bool)
            or not isinstance(shutdown_timeout_s, (int, float))
            or not math.isfinite(shutdown_timeout_s)
            or shutdown_timeout_s <= 0
        ):
            raise ValueError("shutdown_timeout_s must be finite and positive")
        self._node = node
        self._device = device
        self._is_active = is_active
        self._on_accepted = on_accepted
        self._on_error = on_error
        self._tracking_capacity = tracking_capacity
        self._shutdown_timeout_s = shutdown_timeout_s
        # Commands share the lifecycle control group so admission and deactivation
        # cannot pass each other while observation callbacks run independently.
        self._callback_group = node.default_callback_group
        self._status_publisher = node.create_publisher(
            HandCommandStatusBatch,
            "~/command/status",
            STATUS_QOS,
            event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
        )
        self._subscriptions: list[Any] = []
        self._tracked: OrderedDict[int, _TrackedCommand] = OrderedDict()
        self._lock = threading.RLock()
        self._publication_lock = threading.Lock()
        self._activation: object | None = None

    def activate(self, capabilities: DeviceCapabilities) -> None:
        """Create subscriptions for command families supported by the device."""

        if self._subscriptions:
            return
        subscriptions = self._subscriptions
        activation = object()

        def bind_raw(semantic: CommandSemantic) -> Callable[[HandRawCommand], None]:
            return lambda message: self._route(
                lambda: route_raw_command(self._device(), semantic, message), activation
            )

        try:
            if capabilities.command(CommandSemantic.ANGLES) is not None:
                subscriptions.append(
                    self._node.create_subscription(
                        HandJointCommand,
                        "~/command/angles",
                        lambda message: self._handle_angles(message, activation),
                        COMMAND_QOS,
                        callback_group=self._callback_group,
                        event_callbacks=HIGH_RATE_SUBSCRIPTION_EVENTS,
                    )
                )
            for semantic in _RAW_COMMANDS:
                if capabilities.command(semantic) is None:
                    continue
                subscriptions.append(
                    self._node.create_subscription(
                        HandRawCommand,
                        f"~/command/{semantic.value}",
                        bind_raw(semantic),
                        COMMAND_QOS,
                        callback_group=self._callback_group,
                        event_callbacks=HIGH_RATE_SUBSCRIPTION_EVENTS,
                    )
                )
        except Exception:
            self.deactivate()
            raise
        with self._lock:
            self._activation = activation

    def deactivate(self) -> None:
        """Stop admission and boundedly drain publication before reuse."""

        with self._lock:
            self._activation = None
            self._tracked.clear()
        while self._subscriptions:
            self._node.destroy_subscription(self._subscriptions[-1])
            self._subscriptions.pop()
        if not self._publication_lock.acquire(timeout=self._shutdown_timeout_s):
            raise LifecycleError(
                "command status publication did not finish before shutdown deadline",
                operation="deactivate_commands",
            )
        self._publication_lock.release()

    def track(
        self,
        routed: RoutedCommand,
        driver_received_at: float | None = None,
    ) -> None:
        """Register an accepted handle without publishing from the command callback."""

        with self._lock:
            if self._activation is None:
                return
            handle = routed.handle
            tracked = _TrackedCommand(
                client_id=routed.client_id,
                user_sequence=routed.user_sequence,
                publisher_stamp=routed.publisher_stamp,
                driver_received_at=(
                    time.monotonic()
                    if driver_received_at is None
                    else driver_received_at
                ),
                handle=handle,
            )
            dropped_command_id = self._make_room()
            self._tracked[handle.command_id] = tracked
        if dropped_command_id is not None:
            self._report_status_error(
                RuntimeError(
                    "command status tracker capacity exceeded; "
                    f"dropped {dropped_command_id}"
                )
            )

    def publish_updates(self) -> int:
        """Publish changed handle histories in one bounded status batch."""

        with self._lock:
            if self._activation is None:
                return 0
            candidates = tuple(self._tracked.items())

        changed = []
        for command_id, tracked in candidates:
            # If done was already true, the following immutable history is
            # final. Otherwise keep observing, including ACKs during conversion.
            done = tracked.handle.done
            history = tracked.handle.history
            if len(history) == tracked.published_transition_count:
                if done:
                    with self._lock:
                        if self._tracked.get(command_id) is tracked:
                            self._tracked.pop(command_id)
                continue
            changed.append((command_id, tracked, history, done))
        if not changed:
            return 0

        ros_now_ns = self._node.get_clock().now().nanoseconds
        monotonic_now = time.monotonic()
        converted = []
        for command_id, tracked, history, done in changed:
            try:
                message = self._message(
                    tracked,
                    history=history,
                    ros_now_ns=ros_now_ns,
                    monotonic_now=monotonic_now,
                )
            except Exception as error:
                self._report_status_error(error)
                continue
            converted.append((command_id, tracked, message, len(history), done))
        if not converted:
            return 0

        try:
            with self._publication_lock:
                with self._lock:
                    if self._activation is None:
                        return 0
                    active = tuple(
                        item
                        for item in converted
                        if self._tracked.get(item[0]) is item[1]
                        and item[1].published_transition_count < item[3]
                    )
                if not active or not self._node.context.ok():
                    return 0
                self._status_publisher.publish(
                    HandCommandStatusBatch(statuses=[item[2] for item in active])
                )
                with self._lock:
                    for command_id, tracked, _, count, done in active:
                        if self._tracked.get(command_id) is tracked:
                            tracked.published_transition_count = count
                            if done:
                                self._tracked.pop(command_id)
        except Exception as error:
            if self._node.context.ok():
                self._report_status_error(error)
            return 0

        return len(active)

    def destroy(self) -> None:
        """Destroy subscriptions and the command status publisher."""

        self.deactivate()
        with self._lock:
            self._tracked.clear()
        self._node.destroy_publisher(self._status_publisher)

    @property
    def tracked_count(self) -> int:
        with self._lock:
            return len(self._tracked)

    @property
    def has_unfinished_commands(self) -> bool:
        with self._lock:
            return any(not tracked.handle.done for tracked in self._tracked.values())

    def _handle_angles(
        self, message: HandJointCommand, activation: object | None = None
    ) -> None:
        self._route(lambda: route_joint_command(self._device(), message), activation)

    def _route(
        self, submit: Callable[[], RoutedCommand], activation: object | None
    ) -> None:
        lock = getattr(self._node, "_parameter_lock", None)
        with lock if lock is not None else nullcontext():
            # Parameters can block admission across a complete deactivate /
            # activate cycle. Check the subscription token after the wait.
            if activation is not None and self._activation is not activation:
                return
            self._route_locked(submit)

    def _route_locked(self, submit: Callable[[], RoutedCommand]) -> None:
        driver_received_at = time.monotonic()
        if self._activation is None or not self._is_active():
            self._on_error(RuntimeError("lifecycle node is not active"))
            return
        try:
            routed = submit()
            self.track(routed, driver_received_at)
            self._on_accepted()
        except Exception as error:
            self._on_error(error)

    def _message(
        self,
        tracked: _TrackedCommand,
        *,
        history,
        ros_now_ns: int,
        monotonic_now: float,
    ) -> HandCommandStatus:
        return command_status_to_message(
            tracked.handle,
            history=history,
            client_id=tracked.client_id,
            user_sequence=tracked.user_sequence,
            publisher_stamp=tracked.publisher_stamp,
            driver_received_at=tracked.driver_received_at,
            monotonic_now=monotonic_now,
            ros_now_ns=ros_now_ns,
            include_history=self._node.get_parameter("publish_command_history").value,
        )

    def _make_room(self) -> int | None:
        if len(self._tracked) < self._tracking_capacity:
            return None
        for command_id, tracked in tuple(self._tracked.items()):
            if tracked.handle.done:
                self._tracked.pop(command_id)
                return command_id
        command_id, _tracked = self._tracked.popitem(last=False)
        return command_id

    def _report_status_error(self, error: BaseException) -> None:
        self._node.get_logger().error(
            f"command status observation failed: {error}",
            throttle_duration_sec=5.0,
        )


__all__ = ["CommandInterface"]
