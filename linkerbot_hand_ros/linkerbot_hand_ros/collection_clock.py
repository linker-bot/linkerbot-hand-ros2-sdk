"""ROS acquisition timestamps with independent monotonic scheduling."""

from collections import deque
from threading import Lock

from linkerbot_hand.runtime._clock import SystemClock
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration


class CollectionClock(SystemClock):
    def __init__(self, clock, on_change=None):
        self._clock = clock
        self.revision = 0
        self._on_change = on_change
        self._lock = Lock()
        self._ticks = deque(maxlen=1024)
        self._system_offset = SystemClock.time_ns() - round(self.monotonic() * 1e9)
        self._simulated = getattr(clock, "ros_time_is_active", False)
        if self._simulated:
            self._ticks.append((round(self.monotonic() * 1e9), self.time_ns()))
        self._jump = clock.create_jump_callback(
            JumpThreshold(
                min_forward=Duration(nanoseconds=1),
                min_backward=Duration(nanoseconds=-1),
                on_clock_change=True,
            ),
            post_callback=self._changed,
        )

    def _changed(self, jump):
        # The SDK may expose a frame after /clock has advanced. Remember the
        # clock at receipt, including paused time; never advance it by RX lag.
        stamp = round(self.monotonic() * 1e9)
        simulated = getattr(self._clock, "ros_time_is_active", False)
        reset = (
            self._simulated != simulated or jump is None or jump.delta.nanoseconds < 0
        )
        if reset and self._on_change is not None:
            self._on_change()
        value = self.time_ns() if simulated else None
        with self._lock:
            self._ticks.append((stamp, value))
            self._simulated = simulated
            if reset:
                self.revision += 1

    def project_time_ns(self, received_ns):
        """Project SDK monotonic acquisition time, not the ROS publication time."""
        with self._lock:
            if (
                len(self._ticks) == self._ticks.maxlen
                and received_ns < self._ticks[0][0]
            ):
                # No surviving clock evidence. Never relabel stale simulation
                # feedback as a new wall-time sample.
                return None
            for start, value in reversed(self._ticks):
                if start <= received_ns:
                    if value is not None:
                        return value
                    break
        return received_ns + self._system_offset

    def time_ns(self):
        return self._clock.now().nanoseconds

    def time(self):
        return self.time_ns() / 1_000_000_000

    def close(self):
        self._jump.unregister()
