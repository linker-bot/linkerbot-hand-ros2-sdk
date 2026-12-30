import time
from copy import deepcopy
from dataclasses import replace
from itertools import pairwise
from threading import Event, Thread
from types import SimpleNamespace

import pytest
import rclpy
from builtin_interfaces.msg import Time
from linkerbot_hand_ros.benchmark import (
    BenchmarkMeasurements,
    CommandEvent,
    DiagnosticObservation,
    StateEvent,
    evaluate_measurements,
)
from linkerbot_hand_ros.examples.frequency_benchmark import FrequencyBenchmarkNode
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from linkerbot_hand_msgs.msg import (
    HandCommandStatus,
    HandCommandStatusBatch,
    HandCommandTransition,
)

_CLIENT_ID = 17


@pytest.mark.parametrize("unknown", [None, "none"])
def test_unavailable_bus_error_count_is_not_interpreted_as_zero(unknown):
    measurements = _measurements()
    for observation in (
        measurements.start_diagnostic,
        measurements.measurement_end_diagnostic,
        measurements.end_diagnostic,
    ):
        if unknown is None:
            observation.values.pop("transport_bus_errors", None)
        else:
            observation.values["transport_bus_errors"] = unknown
    result = evaluate_measurements(measurements)
    assert result.passed
    assert result.bus_error_delta is None


@pytest.mark.parametrize(
    "start,end,passed,delta", [(4, 4, True, 0), (4, 6, False, 2), (4, 0, False, None)]
)
def test_real_bus_error_increase_or_reset_is_reported(start, end, passed, delta):
    measurements = _measurements()
    measurements.start_diagnostic.values["transport_bus_errors"] = str(start)
    measurements.end_diagnostic.values["transport_bus_errors"] = str(end)
    result = evaluate_measurements(measurements)
    assert result.passed is passed
    assert result.bus_error_delta == delta


@pytest.mark.parametrize("accepted", [True, False])
def test_benchmark_configures_rates_atomically_through_namespaced_service(accepted):
    rclpy.init()
    driver = Node("driver", namespace="/benchmark_compat")
    benchmark = FrequencyBenchmarkNode("/benchmark_compat/driver")
    expected = {
        "angles_hz": 50.0,
        "angle_feedback": "query_only",
        "force_hz": 10.0,
        "diagnostics_verbose": True,
        **{
            f"force_{name}_hz": 0.0
            for name in (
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
                "x",
                "y",
                "z",
            )
        },
        "publish_rate_hz": 50.0,
        "diagnostic_rate_hz": 1.0,
        "publish_command_history": True,
    }
    initial = {
        name: False
        if isinstance(value, bool)
        else "adaptive"
        if isinstance(value, str)
        else value + 5.0
        for name, value in expected.items()
    }
    driver.declare_parameters("", list(initial.items()))
    requests = []

    def validate(parameters):
        requests.append({parameter.name: parameter.value for parameter in parameters})
        return SetParametersResult(successful=accepted, reason="frequency veto")

    driver.add_on_set_parameters_callback(validate)
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    worker = Thread(target=executor.spin)
    worker.start()
    try:
        if accepted:
            benchmark.configure_rates(50.0, 10.0, "query_only", 1.0, 3.0)
            assert {
                name: driver.get_parameter(name).value for name in expected
            } == expected
        else:
            with pytest.raises(RuntimeError, match="frequency veto"):
                benchmark.configure_rates(50.0, 10.0, "query_only", 1.0, 3.0)
            assert {
                name: driver.get_parameter(name).value for name in initial
            } == initial
        assert requests == [expected]
    finally:
        executor.shutdown()
        worker.join(timeout=3.0)
        benchmark.destroy_benchmark()
        benchmark.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()
    assert not worker.is_alive()


def test_benchmark_defers_high_rate_observation_until_capability_discovery():
    rclpy.init()
    node = FrequencyBenchmarkNode("/linkerbot_hand")
    try:
        client_subscriptions = tuple(node.command_client._subscriptions)
        assert not node._observation_subscriptions
        assert all(
            subscription in node.subscriptions for subscription in client_subscriptions
        )

        from linkerbot_hand.capabilities.registry import get_declared_capabilities
        from linkerbot_hand_ros.conversion import device_description_to_message

        node.command_client._update_description(
            device_description_to_message(get_declared_capabilities("O6", side="right"))
        )
        node.start_observing()
        subscriptions = tuple(node._observation_subscriptions)
        node.start_observing()

        assert len(subscriptions) == 2
        assert (
            sum(
                sub.topic_name == "/linkerbot_hand/command/status"
                for sub in node.subscriptions
            )
            == 1
        )
        assert len(node._field_subscriptions) == 1
        assert tuple(node._observation_subscriptions) == subscriptions
        assert all(
            subscription in node.subscriptions
            for subscription in (*client_subscriptions, *subscriptions)
        )
    finally:
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()


def _diagnostic(
    observed_at,
    *,
    generation="1",
    pending=0,
    timeouts=0,
    consecutive_errors=0,
    angle_completed=0,
    angle_command_feedback=0,
    angle_feedback=None,
    feedback_policy="query_only",
    force_completed=0,
    angle_sequence=None,
    force_sequence=None,
):
    angle_feedback = angle_completed if angle_feedback is None else angle_feedback
    return DiagnosticObservation(
        observed_at,
        {
            "connection_generation": generation,
            "connected": "true",
            "pending_commands": str(pending),
            "consecutive_errors": str(consecutive_errors),
            "transport_dropped_frames": "0",
            "transport_route_misses": "0",
            "transport_bus_errors": "0",
            "channel_angles_timeouts": str(timeouts),
            "channel_force_timeouts": "0",
            "channel_angles_completed_reads": str(angle_completed),
            "channel_angles_command_feedback_samples": str(angle_command_feedback),
            "channel_angles_feedback_samples": str(angle_feedback),
            "channel_angles_feedback_policy": feedback_policy,
            "channel_force_completed_reads": str(force_completed),
            "channel_angles_sequence": str(
                angle_completed if angle_sequence is None else angle_sequence
            ),
            "channel_force_sequence": str(
                force_completed if force_sequence is None else force_sequence
            ),
        },
    )


def _state_events(channel, *, publications):
    return tuple(
        StateEvent(
            channel,
            index * 10 / publications,
            True,
            False,
        )
        for index in range(publications + 1)
    )


def _measurements(
    *,
    angle_sequence=500,
    angle_publications=None,
    angle_reads=500,
    angle_command_feedback=0,
    angle_feedback=None,
    feedback_policy="query_only",
    tactile=False,
):
    sent = tuple(index / 50 for index in range(500))
    commands = tuple(
        CommandEvent(
            observed_at=value + 0.005,
            client_id=_CLIENT_ID,
            user_sequence=index + 1,
            publisher_at=value,
            driver_received_at=value + 0.001,
            transition_at=value + transition_offset,
            stage=stage,
            ack_support=HandCommandStatus.ACK_UNSUPPORTED,
        )
        for index, value in enumerate(sent)
        for stage, transition_offset in (
            (HandCommandStatus.STAGE_ACCEPTED, 0.0015),
            (HandCommandStatus.STAGE_DISPATCHED, 0.003),
        )
    )
    angle_publications = (
        angle_sequence if angle_publications is None else angle_publications
    )
    states = list(
        _state_events(
            "angles",
            publications=angle_publications,
        )
    )
    if tactile:
        states.extend(_state_events("tactile", publications=300))
    end_diagnostic = _diagnostic(
        10,
        angle_completed=angle_reads,
        angle_sequence=angle_sequence,
        angle_command_feedback=angle_command_feedback,
        angle_feedback=(angle_reads if angle_feedback is None else angle_feedback),
        feedback_policy=feedback_policy,
        force_completed=300 if tactile else 0,
    )
    return BenchmarkMeasurements(
        client_id=_CLIENT_ID,
        requested_angle_hz=50,
        requested_tactile_hz=30 if tactile else 0,
        angle_feedback_policy=feedback_policy,
        started_at=0,
        ended_at=10,
        sent_at=sent,
        state_events=tuple(states),
        command_events=commands,
        diagnostic_period_s=10.0,
        start_diagnostic=_diagnostic(0, feedback_policy=feedback_policy),
        measurement_end_diagnostic=end_diagnostic,
        end_diagnostic=end_diagnostic,
    )


def test_equal_workload_passes_at_requested_angle_rate():
    result = evaluate_measurements(_measurements())

    assert result.passed
    assert result.command_publish_hz == 50
    assert result.command_received_hz == 50
    assert result.command_accepted_hz == 50
    assert result.command_terminal_hz == 50
    assert result.command_dispatch_hz == 50
    assert result.angle_feedback_hz == 50
    assert result.angle_command_feedback_hz == 0
    assert result.angle_read_completion_hz == 50
    assert result.angle_cache_update_hz == 50
    assert result.angle_ros_publish_hz == 50
    assert result.tactile_read_completion_hz is None
    assert result.publish_to_receive_latency.sample_count == 500
    assert result.publish_to_receive_latency.p95_ms == pytest.approx(1.0)
    assert result.receive_to_accept_latency.p95_ms == pytest.approx(0.5)
    assert result.accept_to_dispatch_latency.p95_ms == pytest.approx(1.5)
    assert result.publish_to_dispatch_latency.p95_ms == pytest.approx(3.0)


def test_read_completion_rate_is_not_inflated_by_device_reports():
    result = evaluate_measurements(
        _measurements(
            angle_sequence=1_000,
            angle_publications=500,
            angle_reads=300,
        )
    )

    assert not result.passed
    assert result.angle_read_completion_hz == 30
    assert result.angle_cache_update_hz == 100
    assert result.angle_ros_publish_hz == 50
    assert any("角度主动查询完成频率" in reason for reason in result.reasons)


def test_command_feedback_policy_uses_verified_echoes_instead_of_active_reads():
    result = evaluate_measurements(
        _measurements(
            angle_reads=0,
            angle_command_feedback=500,
            angle_feedback=500,
            feedback_policy="command_feedback_only",
        )
    )

    assert result.passed
    assert result.angle_read_completion_hz == 0
    assert result.angle_command_feedback_hz == 50
    assert result.angle_feedback_hz == 50


def test_adaptive_policy_accepts_combined_query_and_command_feedback() -> None:
    result = evaluate_measurements(
        _measurements(
            angle_reads=200,
            angle_command_feedback=300,
            angle_feedback=500,
            feedback_policy="adaptive",
        )
    )

    assert result.passed
    assert result.angle_read_completion_hz == 20
    assert result.angle_command_feedback_hz == 30
    assert result.angle_feedback_hz == 50


def test_low_cache_and_ros_rates_are_reported_separately():
    result = evaluate_measurements(_measurements(angle_sequence=300))

    assert not result.passed
    assert result.angle_read_completion_hz == 50
    assert result.angle_cache_update_hz == 30
    assert result.angle_ros_publish_hz == 30


def test_ros_publication_loss_cannot_be_hidden_by_cache_sequence_jumps():
    result = evaluate_measurements(
        _measurements(angle_sequence=500, angle_publications=300)
    )

    assert not result.passed
    assert result.angle_read_completion_hz == 50
    assert result.angle_cache_update_hz == 50
    assert result.angle_ros_publish_hz == 30
    assert any("角度 ROS 发布频率" in reason for reason in result.reasons)


def test_complete_tactile_rate_is_evaluated_independently():
    result = evaluate_measurements(_measurements(tactile=True))

    assert result.passed
    assert result.tactile_read_completion_hz == 30
    assert result.tactile_cache_update_hz == 30
    assert result.tactile_ros_publish_hz == 30


def test_drain_reads_do_not_inflate_measurement_rate():
    measurements = _measurements()
    drained = _diagnostic(11, angle_completed=600)

    result = evaluate_measurements(replace(measurements, end_diagnostic=drained))

    assert result.passed
    assert result.angle_read_completion_hz == 50


def test_polling_counter_reset_cannot_be_reported_as_a_read_rate():
    measurements = _measurements()
    start = _diagnostic(0, angle_completed=100)
    measurement_end = _diagnostic(10, angle_completed=50)

    result = evaluate_measurements(
        replace(
            measurements,
            start_diagnostic=start,
            measurement_end_diagnostic=measurement_end,
            end_diagnostic=measurement_end,
        )
    )

    assert not result.passed
    assert result.angle_read_completion_hz is None
    assert any("角度有效反馈频率 unknown" in reason for reason in result.reasons)
    assert any("角度主动查询完成频率 unknown" in reason for reason in result.reasons)


def test_failed_commands_fail_while_sparse_superseded_targets_are_reported():
    measurements = _measurements()
    events = tuple(
        replace(
            event,
            stage=(
                HandCommandStatus.STAGE_FAILED
                if event.user_sequence == 1
                else HandCommandStatus.STAGE_SUPERSEDED
            ),
        )
        if event.stage == HandCommandStatus.STAGE_DISPATCHED
        and event.user_sequence in {1, 2}
        else event
        for event in measurements.command_events
    )

    result = evaluate_measurements(replace(measurements, command_events=events))

    assert not result.passed
    assert result.failed_commands == 1
    assert result.superseded_commands == 1
    assert result.command_dispatch_hz == 49.8


def test_sparse_latest_wins_replacement_passes_when_dispatch_rate_is_sufficient():
    measurements = _measurements()
    events = tuple(
        replace(event, stage=HandCommandStatus.STAGE_SUPERSEDED)
        if event.stage == HandCommandStatus.STAGE_DISPATCHED
        and event.user_sequence == 1
        else event
        for event in measurements.command_events
    )

    result = evaluate_measurements(replace(measurements, command_events=events))

    assert result.passed
    assert result.superseded_commands == 1
    assert result.command_dispatch_hz == 49.9


@pytest.mark.parametrize("count, passed", [(5, True), (6, False)])
def test_superseded_limit_is_inclusive_and_counts_unique_accepted_commands(
    count, passed
):
    measurements = _measurements()
    events = tuple(
        replace(event, stage=HandCommandStatus.STAGE_SUPERSEDED)
        if event.stage == HandCommandStatus.STAGE_DISPATCHED
        and event.user_sequence <= count
        else event
        for event in measurements.command_events
    )
    # A status batch can repeat the complete transition history.
    result = evaluate_measurements(
        replace(measurements, command_events=events + events[:2])
    )
    assert result.passed is passed
    assert result.superseded_ratio == count / 500
    assert result.command_dispatch_hz >= 49
    assert any("SUPERSEDED" in reason for reason in result.reasons) is not passed


def test_replacement_fails_when_actual_dispatch_rate_drops_below_threshold():
    measurements = _measurements()
    events = tuple(
        replace(event, stage=HandCommandStatus.STAGE_SUPERSEDED)
        if event.stage == HandCommandStatus.STAGE_DISPATCHED
        and event.user_sequence <= 51
        else event
        for event in measurements.command_events
    )

    result = evaluate_measurements(replace(measurements, command_events=events))

    assert not result.passed
    assert result.command_terminal_hz == 50
    assert result.command_dispatch_hz == 44.9
    assert any("实际下发频率" in reason for reason in result.reasons)


def test_received_and_accepted_rates_identify_the_loss_boundary():
    measurements = _measurements()
    missing_received = tuple(
        replace(event, driver_received_at=None) if event.user_sequence <= 51 else event
        for event in measurements.command_events
    )

    received_result = evaluate_measurements(
        replace(measurements, command_events=missing_received)
    )

    assert received_result.command_received_hz == 44.9
    assert received_result.command_accepted_hz == 50
    assert any("驱动收到命令频率" in reason for reason in received_result.reasons)

    missing_accepted = tuple(
        event
        for event in measurements.command_events
        if not (
            event.stage == HandCommandStatus.STAGE_ACCEPTED
            and event.user_sequence <= 51
        )
    )
    accepted_result = evaluate_measurements(
        replace(measurements, command_events=missing_accepted)
    )

    assert accepted_result.command_received_hz == 50
    assert accepted_result.command_accepted_hz == 44.9
    assert accepted_result.command_dispatch_hz == 50
    assert any("SDK ACCEPTED 频率" in reason for reason in accepted_result.reasons)


def test_foreign_client_sequence_collision_cannot_inflate_results():
    measurements = _measurements()
    foreign = tuple(
        replace(event, client_id=99) for event in measurements.command_events[:102]
    )

    result = evaluate_measurements(
        replace(
            measurements,
            command_events=(*measurements.command_events, *foreign),
        )
    )

    assert result.passed
    assert result.command_received_hz == 50
    assert result.command_accepted_hz == 50
    assert result.command_dispatch_hz == 50


def test_status_callback_uses_full_history_and_ignores_foreign_client():
    rclpy.init()
    node = FrequencyBenchmarkNode("/linkerbot_hand")
    try:
        client_id = node.command_client.client_id
        status = HandCommandStatus(
            client_id=client_id,
            user_sequence=7,
            publisher_stamp=Time(sec=10),
            driver_received_stamp=Time(sec=10, nanosec=1_000_000),
            stage=HandCommandStatus.STAGE_ACKNOWLEDGED,
            ack_support=HandCommandStatus.ACK_SUPPORTED,
            transitions=[
                HandCommandTransition(
                    stage=HandCommandStatus.STAGE_ACCEPTED,
                    stamp=Time(sec=10, nanosec=2_000_000),
                ),
                HandCommandTransition(
                    stage=HandCommandStatus.STAGE_DISPATCHED,
                    stamp=Time(sec=10, nanosec=3_000_000),
                ),
                HandCommandTransition(
                    stage=HandCommandStatus.STAGE_ACKNOWLEDGED,
                    stamp=Time(sec=10, nanosec=4_000_000),
                ),
            ],
        )

        foreign = deepcopy(status)
        foreign.client_id = client_id + 1
        node.command_client._update_status_batch(
            HandCommandStatusBatch(statuses=[foreign, status])
        )

        assert [event.stage for event in node.command_events] == [
            HandCommandStatus.STAGE_ACCEPTED,
            HandCommandStatus.STAGE_DISPATCHED,
            HandCommandStatus.STAGE_ACKNOWLEDGED,
        ]
        assert all(event.client_id == client_id for event in node.command_events)
    finally:
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()


def test_generation_change_and_health_timeout_fail_the_candidate():
    measurements = _measurements()
    states = list(measurements.state_events)
    measurement_end = _diagnostic(
        10,
        generation="2",
        timeouts=1,
        angle_completed=500,
    )
    end = _diagnostic(
        11,
        generation="2",
        timeouts=1,
        angle_completed=550,
    )

    result = evaluate_measurements(
        replace(
            measurements,
            state_events=tuple(states),
            measurement_end_diagnostic=measurement_end,
            end_diagnostic=end,
        )
    )

    assert not result.passed
    assert any("连接代次" in reason for reason in result.reasons)
    assert any("channel_angles_timeouts" in reason for reason in result.reasons)


def test_intermediate_reconnect_cannot_be_hidden_by_matching_endpoints():
    measurements = _measurements()
    result = evaluate_measurements(
        replace(measurements, diagnostics=(_diagnostic(5, generation="2"),))
    )
    assert not result.passed
    assert any("连接代次" in reason for reason in result.reasons)


def test_nonzero_consecutive_error_gauge_fails_even_when_start_was_higher():
    measurements = _measurements()

    result = evaluate_measurements(
        replace(
            measurements,
            start_diagnostic=_diagnostic(0, consecutive_errors=2),
            end_diagnostic=_diagnostic(10, consecutive_errors=1),
        )
    )

    assert not result.passed
    assert any("连续 SDK 错误当前为 1" in reason for reason in result.reasons)


@pytest.mark.parametrize("key", ["channel_angles_sequence", "channel_force_sequence"])
def test_missing_sdk_counter_is_unavailable_instead_of_ros_reception_fallback(key):
    measurements = _measurements(tactile=True)
    measurements.measurement_end_diagnostic.values.pop(key)
    result = evaluate_measurements(measurements)
    assert not result.passed
    assert (
        result.angle_cache_update_hz
        if key == "channel_angles_sequence"
        else result.tactile_cache_update_hz
    ) is None
    assert result.angle_ros_publish_hz == 50
    assert result.tactile_ros_publish_hz == 30


def test_intermediate_counter_reset_invalidates_round_even_after_catchup():
    measurements = _measurements()
    result = evaluate_measurements(
        replace(
            measurements,
            diagnostics=(
                _diagnostic(3, angle_completed=200, angle_sequence=200),
                _diagnostic(4, angle_completed=1, angle_sequence=1),
            ),
        )
    )
    assert not result.passed
    assert any("重置" in reason for reason in result.reasons)
    assert result.angle_cache_update_hz is None


def test_one_hz_angles_and_one_hz_tactile_are_not_added_together():
    measurements = _measurements(tactile=True)
    end = _diagnostic(10, angle_completed=10, angle_sequence=10, force_completed=10)
    states = (
        *_state_events("angles", publications=10),
        *_state_events("tactile", publications=10),
    )
    result = evaluate_measurements(
        replace(
            measurements,
            state_events=states,
            measurement_end_diagnostic=end,
            end_diagnostic=end,
        )
    )
    assert result.angle_cache_update_hz == result.tactile_cache_update_hz == 1
    assert result.angle_ros_publish_hz == result.tactile_ros_publish_hz == 1


def test_drain_state_events_do_not_inflate_ros_reception_rate():
    measurements = _measurements()
    extra = (StateEvent("angles", 10.001, True, False),) * 100
    result = evaluate_measurements(
        replace(measurements, state_events=(*measurements.state_events, *extra))
    )
    assert result.passed and result.angle_ros_publish_hz == 50


@pytest.mark.parametrize("generation", [None, "2"])
def test_counter_rates_are_unavailable_when_generation_is_missing_or_changes(
    generation,
):
    measurements = _measurements()
    if generation is None:
        measurements.measurement_end_diagnostic.values.pop("connection_generation")
    else:
        measurements.measurement_end_diagnostic.values["connection_generation"] = (
            generation
        )
    result = evaluate_measurements(measurements)
    assert not result.passed
    assert result.angle_cache_update_hz is None
    assert result.angle_feedback_hz is None


def test_short_burst_does_not_hide_a_long_gap_in_ros_reception():
    measurements = _measurements()
    events = tuple(StateEvent("angles", i / 5000, True, False) for i in range(50))
    result = evaluate_measurements(replace(measurements, state_events=events))
    assert not result.passed
    assert result.angle_cache_update_hz == 50
    assert result.angle_ros_publish_hz == 5


def _one_hz_diagnostics():
    measurements = _measurements()
    return replace(
        measurements,
        diagnostic_period_s=1.0,
        diagnostics=tuple(
            _diagnostic(second, angle_completed=50 * second) for second in range(1, 10)
        ),
    )


def test_continuous_one_hz_diagnostics_cover_the_measurement_window():
    result = evaluate_measurements(_one_hz_diagnostics())
    assert result.passed
    assert result.angle_cache_update_hz == 50


@pytest.mark.parametrize("at", [4.0, 10.5])
@pytest.mark.parametrize(
    "failure", ["disconnected", "reconnecting", "missing_connected"]
)
def test_transient_connection_failures_cannot_pass_even_after_recovery(at, failure):
    measurements = _one_hz_diagnostics()
    bad = _diagnostic(at, angle_completed=min(500, int(50 * at)))
    if failure == "disconnected":
        bad.values["connected"] = "false"
    elif failure == "reconnecting":
        bad.values["connection_state"] = "reconnecting"
    else:
        bad.values.pop("connected")
    result = evaluate_measurements(
        replace(
            measurements,
            diagnostics=(*measurements.diagnostics, bad),
            end_diagnostic=_diagnostic(11, angle_completed=500),
        )
    )
    assert not result.passed and result.interrupted
    assert any("连接" in reason for reason in result.reasons)


def test_fast_measurements_cannot_pass_an_incomplete_requested_window():
    result = evaluate_measurements(replace(_measurements(), requested_duration_s=20.0))
    assert not result.passed and result.interrupted
    assert any("窗口未完成" in reason for reason in result.reasons)


@pytest.mark.parametrize("duration", [0, -1, float("nan"), float("inf")])
def test_invalid_requested_window_duration_is_rejected(duration):
    with pytest.raises(ValueError, match="requested_duration_s"):
        evaluate_measurements(replace(_measurements(), requested_duration_s=duration))


class _OfflineWindow:
    clear_observations = FrequencyBenchmarkNode.clear_observations
    latest_diagnostic = FrequencyBenchmarkNode.latest_diagnostic

    def __init__(self, failure):
        self.origin = None
        self.failure = failure
        self.failed_at = None
        self.sent = 0
        self.last_sent_at = None
        self.state_events = []
        self.command_events = []
        self.diagnostic_observations = [_diagnostic(time.monotonic() - 1)]
        self.command_client = SimpleNamespace(
            client_id=_CLIENT_ID, set_percent_angles=self.send
        )

    def send(self, values):
        self.sent += 1
        self.last_sent_at = time.monotonic()
        self.state_events.append(StateEvent("angles", self.last_sent_at, True, False))
        self.command_events.extend(
            CommandEvent(
                self.last_sent_at,
                _CLIENT_ID,
                self.sent,
                self.last_sent_at,
                self.last_sent_at,
                self.last_sent_at,
                stage,
                HandCommandStatus.ACK_UNSUPPORTED,
            )
            for stage in (
                HandCommandStatus.STAGE_ACCEPTED,
                HandCommandStatus.STAGE_DISPATCHED,
            )
        )
        return SimpleNamespace(user_sequence=self.sent)

    def spin(self, node, timeout_sec):
        time.sleep(timeout_sec)
        now = time.monotonic()
        if self.origin is None:
            self.origin = now
            self.diagnostic_observations.append(_diagnostic(now))
            return
        failed = self.failure is not None and now - self.origin >= 0.4
        if now - self.latest_diagnostic.observed_at >= 0.1 or (
            failed and self.failed_at is None
        ):
            diagnostic = _diagnostic(now, angle_completed=self.sent)
            if failed:
                self.failed_at = self.failed_at or now
                if self.failure == "disconnected":
                    diagnostic.values["connected"] = "false"
                elif self.failure == "reconnecting":
                    diagnostic.values["connection_state"] = "reconnecting"
                elif self.failure == "generation":
                    diagnostic.values["connection_generation"] = "2"
            self.diagnostic_observations.append(diagnostic)


@pytest.mark.parametrize(
    "failure", [None, "disconnected", "reconnecting", "generation", "shutdown"]
)
def test_real_window_requires_full_duration_and_releases_events(failure, monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    node = _OfflineWindow(failure)
    monkeypatch.setattr(benchmark.rclpy, "spin_once", node.spin)
    monkeypatch.setattr(
        benchmark.rclpy,
        "ok",
        lambda: (
            failure != "shutdown"
            or node.origin is None
            or time.monotonic() - node.origin < 0.4
        ),
    )
    parsed = SimpleNamespace(
        startup_timeout=2.0,
        duration=1.0,
        drain_time=0.12,
        tactile_hz=0.0,
        angle_feedback="query_only",
        diagnostic_hz=10.0,
        minimum_ratio=0.9,
        angle_amplitude=0.0,
    )
    result = benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
    assert result.passed is (failure is None)
    assert result.interrupted is (failure is not None)
    assert not node.state_events and not node.command_events
    assert len(node.diagnostic_observations) == 1
    if failure is not None:
        assert node.last_sent_at - node.origin < 0.42
        if failure != "shutdown":
            assert node.last_sent_at < node.failed_at


def test_disconnect_queued_after_baseline_blocks_first_command(monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    node = _OfflineWindow(None)

    def spin(node, timeout_sec):
        if node.origin is None:
            node.spin(node, 0)
        else:
            node.diagnostic_observations.append(
                _diagnostic(time.monotonic(), generation="2")
            )

    monkeypatch.setattr(benchmark.rclpy, "spin_once", spin)
    monkeypatch.setattr(benchmark.rclpy, "ok", lambda: True)
    parsed = benchmark._parse_args(["--duration", "1", "--drain-time", "0.01"])
    result = benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
    assert result.interrupted
    assert node.sent == 0


def test_delayed_sender_does_not_burst_to_catch_up(monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    now = 0.0
    calls = []

    def wait(seconds):
        nonlocal now
        now += seconds
        if len(calls) == 1:
            now += 0.0009  # Wake up just before the following 1 ms slot.

    def send(values):
        calls.append(now)
        return SimpleNamespace(user_sequence=len(calls))

    monkeypatch.setattr(benchmark, "time", SimpleNamespace(monotonic=lambda: now))
    monkeypatch.setattr(benchmark.rclpy, "ok", lambda: True)
    benchmark._send_window_commands(
        SimpleNamespace(set_percent_angles=send),
        SimpleNamespace(duration=0.005, angle_amplitude=0),
        1000.0,
        (50.0,) * 6,
        0.0,
        SimpleNamespace(is_set=lambda: False, wait=wait),
    )
    assert len(calls) >= 4
    assert min(b - a for a, b in pairwise(calls)) >= 0.00074
    assert calls[-1] < 0.005


def test_slow_callback_does_not_block_sender_and_errors_join_the_sender(monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    node = _OfflineWindow(None)
    in_callback = Event()
    published = Event()

    def send(values):
        assert in_callback.wait(1)
        publication = node.send(values)
        if node.sent == 2:
            published.set()
        return publication

    def spin(node, timeout_sec):
        if node.origin is None or timeout_sec == 0:
            node.spin(node, 0)
            return
        in_callback.set()
        assert published.wait(1)
        raise RuntimeError("callback error")

    monkeypatch.setattr(node.command_client, "set_percent_angles", send)
    monkeypatch.setattr(benchmark.rclpy, "spin_once", spin)
    monkeypatch.setattr(benchmark.rclpy, "ok", lambda: True)
    parsed = benchmark._parse_args(["--duration", "2"])
    with pytest.raises(RuntimeError, match="callback error"):
        benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
    assert node.sent >= 2
    assert not node.state_events and not node.command_events
    assert len(node.diagnostic_observations) == 1


def test_publisher_failure_stops_the_window_and_is_not_lost(monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    node = _OfflineWindow(None)

    def fail(values):
        raise RuntimeError("command rejected")

    monkeypatch.setattr(node.command_client, "set_percent_angles", fail)
    monkeypatch.setattr(benchmark.rclpy, "spin_once", node.spin)
    monkeypatch.setattr(benchmark.rclpy, "ok", lambda: True)
    parsed = benchmark._parse_args(["--duration", "2"])
    with pytest.raises(RuntimeError, match="command rejected"):
        benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
    assert not node.state_events and not node.command_events
    assert len(node.diagnostic_observations) == 1


def test_window_releases_events_when_evaluation_raises(monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    node = _OfflineWindow(None)
    monkeypatch.setattr(benchmark.rclpy, "spin_once", node.spin)
    monkeypatch.setattr(benchmark.rclpy, "ok", lambda: True)

    def fail(*args, **kwargs):
        raise ValueError("evaluation failed")

    monkeypatch.setattr(benchmark, "evaluate_measurements", fail)
    parsed = SimpleNamespace(
        startup_timeout=2.0,
        duration=1.0,
        drain_time=0.12,
        tactile_hz=0.0,
        angle_feedback="query_only",
        diagnostic_hz=10.0,
        minimum_ratio=0.9,
        angle_amplitude=0.0,
    )
    with pytest.raises(ValueError, match="evaluation failed"):
        benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
    assert not node.state_events and not node.command_events
    assert len(node.diagnostic_observations) == 1


def test_repeated_windows_release_events_and_keep_a_fresh_counter_baseline(monkeypatch):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    node = _OfflineWindow(None)
    monkeypatch.setattr(benchmark.rclpy, "spin_once", node.spin)
    monkeypatch.setattr(benchmark.rclpy, "ok", lambda: True)
    parsed = SimpleNamespace(
        startup_timeout=2.0,
        duration=1.0,
        drain_time=0.12,
        tactile_hz=0.0,
        angle_feedback="query_only",
        diagnostic_hz=10.0,
        minimum_ratio=0.9,
        angle_amplitude=0.0,
    )
    baselines = []
    for _ in range(3):
        result = benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
        assert result.passed
        assert not node.state_events and not node.command_events
        assert len(node.diagnostic_observations) == 1
        baselines.append(node.latest_diagnostic.integer("channel_angles_sequence"))
    assert baselines[0] < baselines[1] < baselines[2]


def test_interrupted_window_aborts_remaining_candidates_without_matching_reason_text(
    monkeypatch,
):
    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    parsed = benchmark._parse_args(
        [
            "--angle-rates",
            "50",
            "100",
            "--no-configure-driver",
            "--continue-after-failure",
        ]
    )
    node = SimpleNamespace(
        start_observing=lambda: None,
        command_client=SimpleNamespace(model="O6", joint_names=("joint",) * 6),
        get_logger=lambda: SimpleNamespace(info=lambda message: None),
    )
    calls = []
    result = replace(
        evaluate_measurements(_measurements()),
        passed=False,
        interrupted=True,
        reasons=("test was interrupted",),
    )

    def window(node, parsed, rate, baseline):
        calls.append(rate)
        return result

    monkeypatch.setattr(benchmark, "spin_until_ready", lambda *args: True)
    monkeypatch.setattr(benchmark, "_spin_until", lambda *args: True)
    monkeypatch.setattr(benchmark, "_resolve_angle_target", lambda *args: (50.0,) * 6)
    monkeypatch.setattr(benchmark, "_warm_up", lambda *args, **kwargs: None)
    monkeypatch.setattr(benchmark, "_log_result", lambda *args: None)
    monkeypatch.setattr(benchmark, "_run_window", window)
    node.state_events = []
    with pytest.raises(RuntimeError, match="中止剩余频率"):
        benchmark._run(parsed, node)
    assert calls == [50.0]


@pytest.mark.parametrize("failure", ["old_start", "future_start", "early_end", "gap"])
def test_diagnostic_coverage_failure_cannot_pass_with_fast_burst_or_late_drain(failure):
    measurements = _one_hz_diagnostics()
    if failure == "old_start":
        measurements = replace(measurements, start_diagnostic=_diagnostic(-5))
    elif failure == "future_start":
        measurements = replace(measurements, start_diagnostic=_diagnostic(0.1))
    elif failure == "early_end":
        measurements = replace(
            measurements,
            start_diagnostic=_diagnostic(-1),
            measurement_end_diagnostic=_diagnostic(0.1, angle_completed=55),
            end_diagnostic=_diagnostic(11, angle_completed=55),
            diagnostics=(),
        )
    else:
        measurements = replace(
            measurements,
            diagnostics=tuple(
                item
                for item in measurements.diagnostics
                if item.observed_at in (1, 2, 8, 9)
            ),
        )
    result = evaluate_measurements(measurements)
    assert not result.passed
    assert result.angle_cache_update_hz is None
    assert result.angle_feedback_hz is None
    assert any("health diagnostics" in reason for reason in result.reasons)


@pytest.mark.parametrize("period", [0, -1, float("nan"), float("inf")])
def test_invalid_diagnostic_period_is_rejected(period):
    with pytest.raises(ValueError, match="diagnostic_period_s"):
        evaluate_measurements(replace(_measurements(), diagnostic_period_s=period))


@pytest.mark.parametrize("fresh", [False, True])
def test_window_requires_a_new_diagnostic_before_sending(fresh, monkeypatch):
    from types import SimpleNamespace

    from linkerbot_hand_ros.examples import frequency_benchmark as benchmark

    rclpy.init()
    node = FrequencyBenchmarkNode("/baseline_test")
    timer = None
    sent = []
    previous = _diagnostic(time.monotonic() - 5)
    node.diagnostic_observations.append(previous)
    monkeypatch.setattr(
        node.command_client,
        "set_percent_angles",
        lambda values: sent.append(values) or SimpleNamespace(user_sequence=len(sent)),
    )
    monkeypatch.setattr(benchmark, "evaluate_measurements", lambda m, **kw: m)
    if fresh:
        timer = node.create_timer(
            0.005,
            lambda: node.diagnostic_observations.append(_diagnostic(time.monotonic())),
        )
    parsed = SimpleNamespace(
        startup_timeout=0.1,
        duration=0.03,
        drain_time=0.01,
        tactile_hz=0,
        angle_feedback="query_only",
        minimum_ratio=0.9,
        diagnostic_hz=200.0,
        angle_amplitude=0.0,
    )
    try:
        if fresh:
            result = benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
            assert result.start_diagnostic is not previous
            assert result.start_diagnostic.observed_at <= result.started_at
            assert result.diagnostic_period_s == 0.005
            assert sent
        else:
            with pytest.raises(RuntimeError, match="新的 health diagnostics"):
                benchmark._run_window(node, parsed, 50.0, (50.0,) * 6)
            assert not sent
    finally:
        if timer is not None:
            node.destroy_timer(timer)
        node.destroy_benchmark()
        node.destroy_node()
        rclpy.try_shutdown()
