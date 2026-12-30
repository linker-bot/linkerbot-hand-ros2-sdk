"""Lifecycle and callback contracts for the HandDevice ROS path."""

from __future__ import annotations

import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest
import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticStatus
from fakes_v1 import DeviceBuilder
from linkerbot_hand import (
    AckSupport,
    CommandFamily,
    CommandHandle,
    CommandSemantic,
    DataOrigin,
    LifecycleError,
    TelemetrySemantic,
    UnsupportedFirmwareError,
)
from linkerbot_hand.api._readings import FaultSample, L6FaultStatus, SampleMeta
from linkerbot_hand.api._readings import _RawVectorSample as AngleSample
from linkerbot_hand_ros.command_interface import CommandInterface
from linkerbot_hand_ros.command_router import RoutedCommand
from linkerbot_hand_ros.node import CALLBACK_GROUPS_PER_HAND, LinkerbotHandNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter

from linkerbot_hand_msgs.msg import HandJointCommand


class FakePublisher:
    def __init__(self) -> None:
        self.messages: list[object] = []

    def publish(self, message: object) -> None:
        self.messages.append(message)


class FailOncePublisher(FakePublisher):
    def publish(self, message: object) -> None:
        self.messages.append(message)
        if len(self.messages) == 1:
            raise RuntimeError("status publication failed")


class LockProbePublisher(FakePublisher):
    def __init__(self, lock) -> None:
        super().__init__()
        self._lock = lock
        self.lock_was_available = False

    def publish(self, message: object) -> None:
        self.lock_was_available = self._lock.acquire(blocking=False)
        if self.lock_was_available:
            self._lock.release()
        super().publish(message)


class BlockingPublisher(FakePublisher):
    def __init__(self) -> None:
        super().__init__()
        self.started = threading.Event()
        self.release = threading.Event()

    def publish(self, message: object) -> None:
        self.started.set()
        assert self.release.wait(timeout=1.0)
        super().publish(message)


@pytest.fixture
def node_rig():
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        yield node, builder
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def manual_status_node_rig(node_rig):
    node, _builder = node_rig
    node.trigger_configure()
    node.trigger_activate()
    # These tests step publication themselves. Join the real worker before any
    # command or publisher replacement so it cannot consume the same updates.
    node._interfaces._status_worker.stop(1.0)
    assert not node._interfaces._status_worker.active
    return node_rig


@pytest.mark.parametrize("capacity", (0, 513, True))
def test_command_tracking_capacity_matches_bounded_status_batch(
    node_rig,
    capacity,
):
    node, _builder = node_rig

    with pytest.raises(ValueError, match="tracking_capacity"):
        CommandInterface(
            node,
            device=lambda: None,
            is_active=lambda: False,
            on_accepted=lambda: None,
            on_error=lambda _error: None,
            tracking_capacity=capacity,
        )


def test_configure_constructs_no_runtime_io_or_worker_thread(node_rig):
    node, builder = node_rig
    threads_before = {thread.ident for thread in threading.enumerate()}

    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS

    assert len(builder.calls) == 1
    assert builder.runtime_factories[0].calls == 0
    assert not node._interfaces.management.worker_active
    assert not node._interfaces._state_worker.active
    assert not node._interfaces._status_worker.active
    assert {thread.ident for thread in threading.enumerate()} == threads_before


@pytest.mark.parametrize("timeout_s", (None, 0.0, 0.4))
def test_response_timeout_parameter_reaches_sdk_at_configure(node_rig, timeout_s):
    node, builder = node_rig
    if timeout_s is not None:
        result = node.set_parameters_atomically(
            [Parameter("transaction_timeout_s", value=timeout_s)]
        )
        assert result.successful

    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS

    assert node.get_parameter("transaction_timeout_s").value == (timeout_s or 0.0)
    assert builder.calls[0].device_config.transaction_timeout_s == (timeout_s or None)
    rejected = node.set_parameters_atomically(
        [Parameter("transaction_timeout_s", value=0.3)]
    )
    assert not rejected.successful
    assert node._configuration.device_config.transaction_timeout_s == (
        timeout_s or None
    )


def test_configure_only_creates_capability_supported_ros_entities(node_rig):
    node, _builder = node_rig

    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS

    publisher_topics = {name for name, _types in node.get_topic_names_and_types()}
    service_names = {name for name, _types in node.get_service_names_and_types()}
    assert "/linkerbot_hand/state/currents" in publisher_topics
    assert "/linkerbot_hand/state/torques" in publisher_topics
    assert "/linkerbot_hand/clear_faults" in service_names
    assert "/linkerbot_hand/save_parameters" in service_names
    assert "/linkerbot_hand/enable" not in service_names
    assert "/linkerbot_hand/calibrate" not in service_names


@pytest.mark.parametrize(
    "name, value",
    [
        ("recovery_max_attempts", 2),
        ("recovery_timeout_s", 3.0),
        ("recovery_retry_delay_s", 0.1),
    ],
)
def test_recovery_policy_is_configure_only_and_reaches_device(node_rig, name, value):
    node, builder = node_rig
    assert node.set_parameters_atomically([Parameter(name, value=value)]).successful
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert getattr(builder.calls[0].device_config, name) == value
    replacement = 4 if isinstance(value, int) else 4.0
    assert not node.set_parameters_atomically(
        [Parameter(name, value=replacement)]
    ).successful
    assert node.get_parameter(name).value == value


def test_metadata_update_excludes_lifecycle_transition_but_allows_diagnostics(node_rig):
    node, _builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    timer = interfaces.description_timer
    transition = next(s for s in node.services if s.srv_name.endswith("/change_state"))
    group = timer.callback_group
    assert group.beginning_execution(timer)
    try:
        assert not transition.callback_group.can_execute(transition)
        assert interfaces.diagnostic_timer.callback_group.can_execute(
            interfaces.diagnostic_timer
        )
    finally:
        group.ending_execution(timer)
    assert transition.callback_group.can_execute(transition)


def test_executor_owned_entities_use_isolated_callback_groups(node_rig):
    node, _builder = node_rig

    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS

    interfaces = node._interfaces
    commands = interfaces.commands
    management = interfaces.management
    observation_groups = (
        interfaces._diagnostic_callback_group,
        management._callback_group,
    )
    assert commands._callback_group is node.default_callback_group
    assert all(group is not node.default_callback_group for group in observation_groups)
    groups = (commands._callback_group, *observation_groups)
    assert len({id(group) for group in groups}) == len(groups)
    # The executor sizes its thread pool from this count, so it must track the
    # groups a hand actually owns.
    assert CALLBACK_GROUPS_PER_HAND == len(groups)
    assert interfaces.description_timer.callback_group is node.default_callback_group
    assert (
        interfaces.diagnostic_timer.callback_group
        is interfaces._diagnostic_callback_group
    )

    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    assert commands._subscriptions
    assert all(
        subscription.callback_group is commands._callback_group
        for subscription in commands._subscriptions
    )


def test_lifecycle_opens_on_activate_and_closes_only_on_cleanup(node_rig):
    node, builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    runtime = builder.latest_runtime

    assert runtime.open_count == 1
    assert runtime.polling_plans[-1].angles_hz == 100.0
    assert node._interfaces._state_worker.active
    assert node._interfaces._state_worker.rate_hz == 100.0
    assert node._interfaces._status_worker.active
    assert node._interfaces._status_worker.rate_hz == 100.0
    assert node._interfaces.management.worker_active

    assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    assert runtime.stop_polling_count == 1
    assert runtime.close_count == 0
    assert not node._interfaces._state_worker.active
    assert not node._interfaces._status_worker.active
    assert not node._interfaces.management.worker_active

    assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    assert runtime.close_count == 1
    assert node._device is None


def test_interface_deactivate_stops_admin_worker_after_command_cleanup_error(
    node_rig,
):
    node, _builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    commands = interfaces.commands
    assert commands is not None
    original_deactivate = commands.deactivate

    def fail_command_cleanup():
        raise RuntimeError("command cleanup failed")

    commands.deactivate = fail_command_cleanup
    try:
        with pytest.raises(LifecycleError, match="active ROS interfaces"):
            interfaces.deactivate()
        assert not interfaces.management.worker_active
    finally:
        commands.deactivate = original_deactivate


def test_interface_deactivate_finishes_cleanup_after_keyboard_interrupt(node_rig):
    node, _builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    commands = interfaces.commands
    assert commands is not None
    original_deactivate = commands.deactivate

    def interrupt_command_cleanup():
        raise KeyboardInterrupt

    commands.deactivate = interrupt_command_cleanup
    try:
        with pytest.raises(LifecycleError, match="active ROS interfaces"):
            interfaces.deactivate()
        assert not interfaces._state_worker.active
        assert not interfaces._status_worker.active
        assert not interfaces.management.worker_active
    finally:
        commands.deactivate = original_deactivate


def test_interface_deactivate_attempts_both_periodic_workers_after_stop_error(
    node_rig,
):
    node, _builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    original_state_stop = interfaces._state_worker.stop
    status_stop_calls = 0
    original_status_stop = interfaces._status_worker.stop

    def fail_state_stop(_timeout_s):
        original_state_stop(1.0)
        raise RuntimeError("state worker stop failed")

    def record_status_stop(timeout_s):
        nonlocal status_stop_calls
        status_stop_calls += 1
        original_status_stop(timeout_s)

    interfaces._state_worker.stop = fail_state_stop
    interfaces._status_worker.stop = record_status_stop
    try:
        with pytest.raises(LifecycleError, match="active ROS interfaces"):
            interfaces.deactivate()
    finally:
        interfaces._state_worker.stop = original_state_stop
        interfaces._status_worker.stop = original_status_stop

    assert status_stop_calls == 1
    assert not interfaces._state_worker.active
    assert not interfaces._status_worker.active


def test_activate_firmware_failure_is_closed_and_retryable():
    rclpy.init()
    builder = DeviceBuilder()
    builder.next_open_error = UnsupportedFirmwareError("old firmware")
    node = LinkerbotHandNode(device_factory=builder)
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.FAILURE
        assert not node._active
        assert not node._interfaces.management.worker_active

        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert builder.runtime_factories[-1].calls == 2
        assert builder.latest_runtime.open_count == 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_cached_state_publishes_new_sequence_once_without_active_read(node_rig):
    node, builder = node_rig
    node.trigger_configure()
    node.trigger_activate()
    # Keep the manually stepped cache publication independent of its worker.
    node._interfaces._state_worker.stop(1.0)
    assert not node._interfaces._state_worker.active
    runtime = builder.latest_runtime
    metadata = SampleMeta(
        sequence=1,
        collected_at_ns=round(time.monotonic() * 1000000000),
        connection_generation=1,
        origin=DataOrigin.DEVICE_RESPONSE,
        within_declared_range=True,
    )
    runtime.snapshot = replace(
        runtime.snapshot,
        snapshot_sequence=1,
        angles=AngleSample(
            raw=(255, 128, 204, 178, 153, 0), meta=metadata, sample_name="AngleSample"
        ),
    )
    publisher = FakePublisher()
    state = node._interfaces.snapshot
    original = state._angles_publisher
    state._angles_publisher = publisher
    reads_before = runtime.read_count
    try:
        node._publish_cached_state()
        node._publish_cached_state()
    finally:
        state._angles_publisher = original

    assert len(publisher.messages) == 1
    assert list(publisher.messages[0].raw) == [255.0, 128.0, 204.0, 178.0, 153.0, 0.0]
    assert runtime.read_count == reads_before


@pytest.mark.parametrize("phase", ["already_stopped", "during_publish", "active"])
@pytest.mark.parametrize("channel", ["state", "status", "description", "diagnostics"])
def test_publication_racing_context_shutdown_is_not_an_active_failure(
    manual_status_node_rig, monkeypatch, channel, phase
):
    node, _ = manual_status_node_rig
    interfaces = node._interfaces
    interfaces._state_worker.stop(1.0)
    commands = interfaces.commands
    if channel == "status":
        commands._handle_angles(
            HandJointCommand(
                client_id=1,
                user_sequence=1,
                representation=HandJointCommand.REPRESENTATION_PERCENT,
                values=[50.0] * 6,
            )
        )
    owner, method, publish = {
        "state": (
            interfaces.snapshot,
            "publish_snapshot",
            interfaces.publish_cached_state,
        ),
        "status": (
            commands._status_publisher,
            "publish",
            interfaces.publish_command_status,
        ),
        "description": (
            interfaces.snapshot,
            "publish_description_if_changed",
            interfaces.publish_runtime_description,
        ),
        "diagnostics": (
            interfaces.diagnostic_publisher,
            "publish",
            interfaces.publish_diagnostics,
        ),
    }[channel]

    valid = phase != "already_stopped"
    attempts, errors = [], []
    before = interfaces._metrics.snapshot().state_errors

    def fail(*args, **kwargs):
        nonlocal valid
        attempts.append(True)
        if phase == "during_publish":
            valid = False
        raise RuntimeError("publisher failed")

    with monkeypatch.context() as patch:
        patch.setattr(node.context, "ok", lambda: valid)
        patch.setattr(owner, method, fail)
        patch.setattr(
            node,
            "get_logger",
            lambda: SimpleNamespace(error=lambda message, **kw: errors.append(message)),
        )
        publish()

    assert len(attempts) == int(phase != "already_stopped")
    assert len(errors) == int(phase == "active")
    if errors:
        assert "publisher failed" in errors[0]
    assert interfaces._metrics.snapshot().state_errors - before == int(
        channel == "state" and phase == "active"
    )


def test_query_only_cache_worker_does_not_wake_for_command_feedback(node_rig):
    node, builder = node_rig
    result = node.set_parameters_atomically(
        (Parameter("angle_feedback", value="query_only"),)
    )
    assert result.successful
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    runtime = builder.latest_runtime
    interfaces._state_worker.stop(1.0)
    runtime.snapshot_wait_options.clear()

    interfaces.wait_and_publish_cached_state(0.001)

    assert runtime.snapshot_wait_options == [False]


@pytest.mark.parametrize(
    "origin,expected_count",
    [(DataOrigin.DEVICE_RESPONSE, 1), (DataOrigin.DEVICE_COMMAND_FEEDBACK, 0)],
)
def test_query_only_uses_origin_of_the_exact_snapshot_not_newer_health(
    node_rig, origin, expected_count
):
    node, builder = node_rig
    assert node.set_parameters_atomically(
        [
            Parameter("angle_feedback", value="query_only"),
            Parameter("publish_rate_hz", value=0.0),
        ]
    ).successful
    node.trigger_configure()
    node.trigger_activate()
    runtime = builder.latest_runtime
    runtime.snapshot = replace(
        runtime.snapshot,
        snapshot_sequence=1,
        angles=AngleSample(
            (0,) * 6,
            SampleMeta(1, 1_000_000_000, 1, origin),
        ),
    )
    runtime.health = replace(
        runtime.health,
        channels=(
            SimpleNamespace(
                channel="angles",
                data_age=SimpleNamespace(
                    sequence=2,
                    connection_generation=1,
                    origin=DataOrigin.DEVICE_COMMAND_FEEDBACK
                    if origin is DataOrigin.DEVICE_RESPONSE
                    else DataOrigin.DEVICE_RESPONSE,
                ),
            ),
        ),
    )
    publisher = FakePublisher()
    state = node._interfaces.snapshot
    original = state._angles_publisher
    state._angles_publisher = publisher
    before = runtime.health_get_count
    try:
        node._interfaces._publish_snapshot(node._device.get_snapshot())
    finally:
        state._angles_publisher = original
    assert len(publisher.messages) == expected_count
    assert runtime.health_get_count == before


def test_cache_worker_preserves_waited_snapshot_while_checking_its_session(node_rig):
    node, builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    runtime = builder.latest_runtime
    interfaces._state_worker.stop(1.0)
    changed = replace(runtime.snapshot, snapshot_sequence=17)
    runtime.next_wait_snapshot = changed
    gets_before = runtime.snapshot_get_count
    interfaces.wait_and_publish_cached_state(0.001)

    # The extra cache read validates the session; its older revision must not
    # replace the exact acquisition returned by wait_for_snapshot.
    assert runtime.snapshot_get_count == gets_before + 1
    assert interfaces._last_snapshot.snapshot_sequence == changed.snapshot_sequence


def test_cache_worker_refreshes_sample_ages_after_idle_timeout(node_rig):
    node, builder = node_rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    interfaces = node._interfaces
    runtime = builder.latest_runtime
    interfaces._state_worker.stop(1.0)
    gets_before = runtime.snapshot_get_count

    interfaces.wait_and_publish_cached_state(0.001)

    assert runtime.snapshot_get_count == gets_before + 1


def test_command_callback_routes_raw_angles_without_waiting(manual_status_node_rig):
    node, builder = manual_status_node_rig
    runtime = builder.latest_runtime
    command = runtime.capabilities.command(CommandSemantic.ANGLES)
    assert command is not None
    raw_values = [float(command.range_for(index).minimum) for index in range(6)]
    message = HandJointCommand(
        client_id=29,
        user_sequence=17,
        publisher_stamp=Time(sec=12, nanosec=34),
        representation=HandJointCommand.REPRESENTATION_RAW,
        values=raw_values,
    )
    commands = node._interfaces.commands
    original = commands._status_publisher
    publisher = FakePublisher()
    commands._status_publisher = publisher

    try:
        started = time.monotonic()
        commands._handle_angles(message)
        elapsed = time.monotonic() - started

        assert not publisher.messages
        node._publish_command_status()
    finally:
        commands._status_publisher = original

    assert elapsed < 0.05
    assert runtime.submissions[-1] == (
        CommandSemantic.ANGLES,
        tuple(int(value) for value in raw_values),
    )
    assert runtime.read_count == 0
    assert len(publisher.messages) == 1
    assert len(publisher.messages[0].statuses) == 1
    status = publisher.messages[0].statuses[0]
    assert status.stage == status.STAGE_DISPATCHED
    assert status.client_id == 29
    assert status.publisher_stamp == Time(sec=12, nanosec=34)
    assert status.transitions == []
    assert commands.tracked_count == 0


def test_status_publication_failure_does_not_reclassify_accepted_command(
    manual_status_node_rig,
):
    node, builder = manual_status_node_rig
    runtime = builder.latest_runtime
    commands = node._interfaces.commands
    original = commands._status_publisher
    publisher = FailOncePublisher()
    commands._status_publisher = publisher
    before = node._interfaces._metrics.snapshot()
    try:
        commands._handle_angles(
            HandJointCommand(
                client_id=1,
                user_sequence=18,
                representation=HandJointCommand.REPRESENTATION_PERCENT,
                values=[100.0] * 6,
            )
        )
        after = node._interfaces._metrics.snapshot()

        assert after.command_successes == before.command_successes + 1
        assert after.command_errors == before.command_errors
        assert runtime.submissions[-1][0] is CommandSemantic.ANGLES
        assert commands.tracked_count == 1
        assert not publisher.messages

        node._publish_command_status()
        assert commands.tracked_count == 1
        node._publish_command_status()
        assert commands.tracked_count == 0
        assert len(publisher.messages) == 2
    finally:
        commands._status_publisher = original


def test_status_publication_does_not_hold_command_tracking_lock(
    manual_status_node_rig,
):
    node, _builder = manual_status_node_rig
    commands = node._interfaces.commands
    original = commands._status_publisher
    publisher = LockProbePublisher(commands._lock)
    commands._status_publisher = publisher
    try:
        commands._handle_angles(
            HandJointCommand(
                client_id=1,
                user_sequence=19,
                representation=HandJointCommand.REPRESENTATION_PERCENT,
                values=[100.0] * 6,
            )
        )

        node._publish_command_status()
    finally:
        commands._status_publisher = original

    assert publisher.lock_was_available
    assert len(publisher.messages) == 1


def test_status_uses_one_snapshot_even_when_ack_arrives_during_conversion(
    manual_status_node_rig, monkeypatch
):
    node, _ = manual_status_node_rig
    commands = node._interfaces.commands
    output = FakePublisher()
    monkeypatch.setattr(commands, "_status_publisher", output)
    handle = CommandHandle(
        1,
        CommandFamily.ANGLE_TARGET,
        ack_support=AckSupport.SUPPORTED,
        accepted_at=time.monotonic(),
    )
    handle._mark_dispatched(timestamp=time.monotonic(), sent_frames=1)
    history = CommandHandle.history.fget
    reads = []

    def read(current):
        result = history(current)
        reads.append(len(result))
        if len(reads) == 1:
            current._mark_acknowledged(timestamp=time.monotonic())
        return result

    monkeypatch.setattr(CommandHandle, "history", property(read))
    commands.track(RoutedCommand(1, 2, Time(), handle))
    assert commands.publish_updates() == 1
    assert commands.publish_updates() == 1
    assert commands.publish_updates() == 0
    first, second = (batch.statuses[0] for batch in output.messages)
    assert first.stage == first.STAGE_DISPATCHED
    assert second.stage == second.STAGE_ACKNOWLEDGED
    assert reads == [2, 3]
    assert not commands.tracked_count


def test_changed_command_statuses_share_one_dds_publication(manual_status_node_rig):
    node, _builder = manual_status_node_rig
    commands = node._interfaces.commands
    original = commands._status_publisher
    publisher = FakePublisher()
    commands._status_publisher = publisher
    try:
        for sequence in (21, 22):
            commands._handle_angles(
                HandJointCommand(
                    client_id=1,
                    user_sequence=sequence,
                    representation=HandJointCommand.REPRESENTATION_PERCENT,
                    values=[100.0] * 6,
                )
            )

        assert commands.publish_updates() == 2
    finally:
        commands._status_publisher = original

    assert len(publisher.messages) == 1
    assert [status.user_sequence for status in publisher.messages[0].statuses] == [
        21,
        22,
    ]


def test_command_deactivate_waits_for_inflight_status_publication(
    manual_status_node_rig,
):
    node, _builder = manual_status_node_rig
    commands = node._interfaces.commands
    original = commands._status_publisher
    publisher = BlockingPublisher()
    commands._status_publisher = publisher
    commands._handle_angles(
        HandJointCommand(
            client_id=1,
            user_sequence=20,
            representation=HandJointCommand.REPRESENTATION_PERCENT,
            values=[100.0] * 6,
        )
    )
    publishing = threading.Thread(target=commands.publish_updates)
    deactivated = threading.Event()
    deactivating = threading.Thread(
        target=lambda: (commands.deactivate(), deactivated.set())
    )
    try:
        publishing.start()
        assert publisher.started.wait(timeout=1.0)
        deactivating.start()
        assert not deactivated.wait(timeout=0.05)

        publisher.release.set()
        publishing.join(timeout=1.0)
        deactivating.join(timeout=1.0)
    finally:
        publisher.release.set()
        publishing.join(timeout=1.0)
        deactivating.join(timeout=1.0)
        commands._status_publisher = original

    assert not publishing.is_alive()
    assert not deactivating.is_alive()
    assert deactivated.is_set()
    assert commands.tracked_count == 0
    assert commands.publish_updates() == 0


def test_diagnostics_reads_current_cache_without_device_io(node_rig):
    node, builder = node_rig
    node.trigger_configure()
    node.trigger_activate()
    # Isolate this callback's reads from the concurrent cache publisher.
    node._interfaces._state_worker.stop(1.0)
    runtime = builder.latest_runtime
    publisher = FakePublisher()
    original = node._interfaces.diagnostic_publisher
    node._interfaces.diagnostic_publisher = publisher
    before = (
        runtime.health_get_count,
        runtime.snapshot_get_count,
        runtime.read_count,
    )
    try:
        node._publish_diagnostics()
    finally:
        node._interfaces.diagnostic_publisher = original

    assert len(publisher.messages) == 1
    assert runtime.health_get_count == before[0] + 1
    assert runtime.snapshot_get_count == before[1] + 1
    assert runtime.read_count == before[2]


@pytest.mark.parametrize("verbose", [False, True])
def test_fault_diagnostics_update_while_state_publication_is_paused(node_rig, verbose):
    node, builder = node_rig
    assert node.set_parameters_atomically(
        [
            Parameter("publish_rate_hz", value=0.0),
            Parameter("faults_hz", value=10.0),
            Parameter("diagnostics_verbose", value=verbose),
        ]
    ).successful
    node.trigger_configure()
    node.trigger_activate()
    runtime = builder.latest_runtime
    interfaces = node._interfaces
    old_snapshot = interfaces._last_snapshot
    publisher = FakePublisher()
    original = interfaces.diagnostic_publisher
    interfaces.diagnostic_publisher = publisher
    reads_before = runtime.read_count

    def acquire(sequence, code, generation=1):
        runtime.snapshot = replace(
            runtime.snapshot,
            snapshot_sequence=runtime.snapshot.snapshot_sequence + 1,
            connection_generation=generation,
            faults=FaultSample(
                (code,) * 6,
                SampleMeta(
                    sequence,
                    sequence * 1_000_000_000,
                    generation,
                    DataOrigin.DEVICE_RESPONSE,
                ),
                statuses=(L6FaultStatus(code),) * 6,
            ),
        )
        runtime.health = replace(
            runtime.health,
            connection_generation=generation,
            channels=(
                SimpleNamespace(
                    channel="faults",
                    requested_hz=10.0,
                    achieved_hz=10.0,
                    missed_deadlines=0,
                    timeouts=0,
                    completed_reads=sequence,
                    command_feedback_samples=0,
                    feedback_samples=sequence,
                    feedback_policy=None,
                    paused=False,
                    data_age=SimpleNamespace(
                        sequence=sequence,
                        connection_generation=generation,
                        origin=DataOrigin.DEVICE_RESPONSE,
                        age_s=0.0,
                        valid=True,
                        stale=False,
                    ),
                ),
            ),
        )

    def diagnostic():
        interfaces.publish_diagnostics()
        return next(
            s for s in publisher.messages[-1].status if s.name.endswith(": faults")
        )

    try:
        acquire(1, 4)
        result = diagnostic()
        assert result.level == DiagnosticStatus.ERROR
        assert "phase_a_over_current" in result.values[0].value
        assert {v.key: v.value for v in result.values}.get("sequence") == (
            "1" if verbose else None
        )
        acquire(1, 0, generation=2)
        assert diagnostic().level == DiagnosticStatus.OK
        node._collection_clock.revision += 1
        assert diagnostic().level == DiagnosticStatus.STALE
        acquire(2, 4, generation=2)
        assert diagnostic().level == DiagnosticStatus.ERROR
    finally:
        interfaces.diagnostic_publisher = original
    assert interfaces._last_snapshot is old_snapshot
    assert runtime.read_count == reads_before


def test_runtime_firmware_degradation_republishes_capability_without_state_io(
    node_rig,
):
    node, builder = node_rig
    node.trigger_configure()
    node.trigger_activate()
    # Isolate these callback reads from the concurrent cache publisher.
    node._interfaces._state_worker.stop(1.0)
    runtime = builder.latest_runtime
    publisher = FakePublisher()
    snapshot = node._interfaces.snapshot
    original = snapshot._capabilities_publisher
    snapshot._capabilities_publisher = publisher
    runtime.capabilities = replace(
        runtime.capabilities,
        firmware_unsupported_telemetry=(TelemetrySemantic.FORCE,),
    )
    before = (
        runtime.snapshot_get_count,
        runtime.health_get_count,
        runtime.capabilities_get_count,
    )
    try:
        node._interfaces.publish_runtime_description()
        node._interfaces.publish_runtime_description()
    finally:
        snapshot._capabilities_publisher = original

    assert len(publisher.messages) == 1
    assert "force" not in [stream.semantic for stream in publisher.messages[0].streams]
    assert runtime.snapshot_get_count == before[0] + 4
    assert runtime.health_get_count == before[1]
    assert runtime.capabilities_get_count == before[2] + 6


def test_parameter_update_contains_runtime_rollback_failures(node_rig, monkeypatch):
    node, _builder = node_rig
    node.trigger_configure()
    node.trigger_activate()
    poll_calls = 0

    def fail_polling_rollback(_plan):
        nonlocal poll_calls
        poll_calls += 1
        if poll_calls > 1:
            raise RuntimeError("polling rollback failed")

    def fail_rate_update(_configuration):
        raise RuntimeError("timer update failed")

    monkeypatch.setattr(node._device, "start_polling", fail_polling_rollback)
    monkeypatch.setattr(node._interfaces, "apply_rates", fail_rate_update)

    result = node.set_parameters_atomically([Parameter("angles_hz", value=50.0)])

    assert not result.successful
    assert "timer update failed" in result.reason
    assert "polling rollback failed" in result.reason
    assert "runtime rollback failed" in result.reason
    assert node._configuration.polling_plan.angles_hz == 100.0
    assert node.get_parameter("angles_hz").value == 100.0
    assert not node._active
    assert node._parameter_fault is not None


def test_one_hundred_lifecycle_cycles_leak_no_admin_threads():
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        for _ in range(100):
            assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
            assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
            assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
            assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS

        runtimes = [
            factory.runtime
            for factory in builder.runtime_factories
            if factory.runtime is not None
        ]
        assert len(runtimes) == 100
        assert sum(runtime.open_count for runtime in runtimes) == 100
        assert sum(runtime.close_count for runtime in runtimes) == 100
        assert not any(
            thread.name == "linkerbot_hand-admin" for thread in threading.enumerate()
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_echo_cannot_start_while_inactive_or_on_unverified_feedback_model(node_rig):
    node, _ = node_rig
    result = node.set_parameters_atomically([Parameter("angle_echo_test", value=True)])
    assert not result.successful
    assert not node.get_parameter("angle_echo_test").value
    node.trigger_configure()
    node.trigger_activate()
    result = node.set_parameters_atomically([Parameter("angle_echo_test", value=True)])
    assert not result.successful
    assert node._active
    assert not node.get_parameter("angle_echo_test").value


def test_web_renewal_never_starts_or_extends_a_replacement_test(node_rig, monkeypatch):
    node, _ = node_rig
    node.trigger_configure()
    node.trigger_activate()
    echo = node._angle_echo
    starts = []

    def start(*_):
        starts.append(True)
        echo.enabled = echo._running = True
        echo._deadline = time.monotonic() + 5
        echo._stop.clear()

    monkeypatch.setattr(type(echo), "validate", staticmethod(lambda *_: None))
    monkeypatch.setattr(echo, "start", start)
    enable = Parameter("angle_echo_test", value=True)
    disable = Parameter("angle_echo_test", value=False)
    token = Parameter("angle_echo_renew", value="lease-1")
    set_params = node.set_parameters_atomically
    assert not set_params([token]).successful
    assert set_params([enable, token]).successful
    assert set_params([token]).successful
    assert set_params([disable]).successful
    assert not set_params([token]).successful
    assert len(starts) == 1
    assert set_params([enable]).successful
    assert not set_params([token]).successful
    assert not set_params([disable, token]).successful
    assert echo.enabled
    assert set_params([disable]).successful


def test_recovering_from_polling_failure_cannot_restart_echo(node_rig, monkeypatch):
    node, _ = node_rig
    node.trigger_configure()
    node.trigger_activate()
    echo = node._angle_echo
    calls = []

    def start(*_):
        calls.append("start")
        echo.enabled = True

    def polling(plan):
        if plan.angles_hz == 40:
            raise RuntimeError("rejected rate")

    monkeypatch.setattr(type(echo), "validate", staticmethod(lambda *_: None))
    monkeypatch.setattr(echo, "start", start)
    monkeypatch.setattr(node._device, "start_polling", polling)
    enable = Parameter("angle_echo_test", value=True)
    assert node.set_parameters_atomically([enable]).successful
    result = node.set_parameters_atomically(
        [
            Parameter("angle_echo_test", value=False),
            Parameter("angles_hz", value=40.0),
        ]
    )
    assert not result.successful and "rejected rate" in result.reason
    assert calls == ["start"] and not echo.enabled
    assert not node.get_parameter("angle_echo_test").value
    assert node.get_parameter("angles_hz").value == 100.0


def test_sensor_information_service_uses_existing_worker_without_sampling_force(
    node_rig,
):
    from linkerbot_hand_msgs.srv import GetSensorInfo

    node, builder = node_rig
    node.trigger_configure()
    node.trigger_activate()
    runtime = builder.latest_runtime
    before = runtime.read_count
    result = node._interfaces.management._get_sensor_info(
        GetSensorInfo.Request(timeout_s=0.5), GetSensorInfo.Response()
    )
    assert result.success
    assert set(result.get_fields_and_field_types()) == {
        "success",
        "sensors",
        "error_code",
        "message",
    }
    assert [s.sensor_name for s in result.sensors] == [
        "thumb",
        "index",
        "middle",
        "ring",
        "pinky",
    ]
    assert list(result.sensors[0].fields) == ["fn"]
    assert (result.sensors[0].rows, result.sensors[0].columns) == (12, 6)
    assert not result.sensors[0].sensor_type
    assert runtime.read_count == before
    node.trigger_deactivate()
    result = node._interfaces.management._get_sensor_info(
        GetSensorInfo.Request(), GetSensorInfo.Response()
    )
    assert not result.success and not result.sensors


def test_sensor_information_service_rejects_a_connection_change(node_rig, monkeypatch):
    from linkerbot_hand_msgs.srv import GetSensorInfo

    node, _ = node_rig
    node.trigger_configure()
    node.trigger_activate()
    node._interfaces._state_worker.stop(1.0)
    device = node._device
    initial_health = device.get_health()
    get_sensor_info = device.get_sensor_info
    changed = False

    def read_then_reconnect(*args, **kwargs):
        nonlocal changed
        info = get_sensor_info(*args, **kwargs)
        changed = True
        return info

    monkeypatch.setattr(device, "get_sensor_info", read_then_reconnect)
    monkeypatch.setattr(
        device,
        "get_health",
        lambda: replace(
            initial_health,
            connection_generation=initial_health.connection_generation + int(changed),
        ),
    )
    result = node._interfaces.management._get_sensor_info(
        GetSensorInfo.Request(timeout_s=0.5), GetSensorInfo.Response()
    )
    assert not result.success and not result.sensors
    assert "connection changed" in result.message


def test_runtime_description_tracks_reconnect_when_state_publication_is_paused(
    node_rig,
):
    node, builder = node_rig
    assert node.set_parameters_atomically(
        [Parameter("publish_rate_hz", value=0.0)]
    ).successful
    node.trigger_configure()
    node.trigger_activate()
    runtime = builder.latest_runtime
    publisher = FakePublisher()
    owner = node._interfaces.snapshot
    original = owner._capabilities_publisher
    owner._capabilities_publisher = publisher
    reads_before = runtime.read_count
    try:
        node._interfaces.publish_runtime_description()
        runtime.snapshot = replace(runtime.snapshot, connection_generation=2)
        node._interfaces.publish_runtime_description()
        node._interfaces.publish_runtime_description()
        assert publisher.messages[-1].connection_generation == 2
        assert [m.connection_generation for m in publisher.messages].count(2) == 1
        assert runtime.read_count == reads_before
    finally:
        owner._capabilities_publisher = original


def test_description_does_not_pair_a_profile_with_a_crossed_connection(
    node_rig, monkeypatch
):
    node, builder = node_rig
    assert node.set_parameters_atomically(
        [Parameter("publish_rate_hz", value=0.0)]
    ).successful
    node.trigger_configure()
    node.trigger_activate()
    runtime = builder.latest_runtime
    publisher = FakePublisher()
    owner = node._interfaces.snapshot
    original_publisher = owner._capabilities_publisher
    owner._capabilities_publisher = publisher
    original_profile = runtime._get_profile
    calls = 0

    def reconnect_during_profile_read():
        nonlocal calls
        calls += 1
        if calls == 2:
            runtime.snapshot = replace(runtime.snapshot, connection_generation=2)
        return original_profile()

    monkeypatch.setattr(runtime, "_get_profile", reconnect_during_profile_read)
    try:
        node._interfaces.publish_runtime_description()
        assert not publisher.messages
        node._interfaces.publish_runtime_description()
        assert publisher.messages[-1].connection_generation == 2
    finally:
        owner._capabilities_publisher = original_publisher
