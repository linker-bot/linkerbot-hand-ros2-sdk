"""ROS clock jumps cancel echo while scheduler waits stay monotonic."""

import threading
import time
from types import SimpleNamespace

from linkerbot_hand.runtime._clock import SystemClock
from linkerbot_hand_ros.collection_clock import CollectionClock
from rclpy.clock import ROSClock
from rclpy.time import Time


def test_clock_preserves_integer_timestamp_native_waits_and_releases_callback():
    callbacks = []
    released = []
    stopped = []

    def create(threshold, *, post_callback):
        callbacks.append(post_callback)
        return SimpleNamespace(unregister=lambda: released.append(True))

    source = SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=0), create_jump_callback=create
    )
    clock = CollectionClock(source, lambda: stopped.append(True))
    assert clock.time_ns() == 0  # simulation time zero is valid
    assert clock.monotonic is SystemClock.monotonic
    assert clock.wait is SystemClock.wait
    assert clock.monotonic() >= time.monotonic() - 1
    assert not clock.wait(threading.Event(), 0)
    callbacks[0](None)
    assert clock.revision == 1 and stopped == [True]
    clock.close()
    assert released == [True]


def test_native_acquisitions_across_pause_forward_jump_rewind_and_clock_switch():
    source = ROSClock()
    stopped = []
    clock = CollectionClock(source, lambda: stopped.append(True))

    def received():
        return round(clock.monotonic() * 1e9)

    try:
        wall = received()
        source._set_ros_time_is_active(True)
        paused = received()
        source.set_ros_time_override(Time(seconds=11, nanoseconds=43))
        after = received()
        assert clock.project_time_ns(paused) == 0
        assert clock.project_time_ns(after) == 11_000_000_043
        assert clock.project_time_ns(wall) > 1_000_000_000_000
        assert clock.revision == len(stopped) == 1
        source.set_ros_time_override(Time(seconds=2))
        assert clock.project_time_ns(received()) == 2_000_000_000
        assert clock.project_time_ns(after) == 11_000_000_043
        source._set_ros_time_is_active(False)
        assert clock.project_time_ns(received()) > 1_000_000_000_000
        assert clock.revision == len(stopped) == 3
    finally:
        clock.close()
