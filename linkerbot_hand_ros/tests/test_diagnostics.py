from dataclasses import replace

from diagnostic_msgs.msg import DiagnosticStatus
from linkerbot_hand import (
    AngleFeedbackPolicy,
    ChannelMetrics,
    CommandFamily,
    CommandFamilyMetrics,
    ConnectionState,
    DataAge,
    DataOrigin,
    ErrorInfo,
    ForceFieldMetrics,
    HealthStatus,
    LifecycleState,
    TransportError,
)
from linkerbot_hand_ros.diagnostics import build_diagnostic_status


def _operational_health() -> HealthStatus:
    return replace(
        HealthStatus.initial(),
        lifecycle_state=LifecycleState.OPEN,
        connection_state=ConnectionState.CONNECTED,
        connected=True,
        polling_active=True,
        connection_generation=3,
        identity_verified=True,
        channels=(
            ChannelMetrics(
                channel="angles",
                requested_hz=100.0,
                achieved_hz=99.5,
                missed_deadlines=0,
                timeouts=0,
                completed_reads=199,
                command_feedback_samples=73,
                feedback_samples=190,
                feedback_policy=AngleFeedbackPolicy.ADAPTIVE,
                data_age=DataAge(
                    channel="angles",
                    age_s=0.002,
                    valid=True,
                    stale=False,
                    sequence=17,
                    connection_generation=3,
                    origin=DataOrigin.DEVICE_RESPONSE,
                ),
            ),
        ),
    )


def test_shared_force_rates_keep_requested_and_physical_frequency_separate():
    health = replace(
        _operational_health(),
        force_fields=(
            ForceFieldMetrics("fn", 20, 20, 19.8, "force", True),
            ForceFieldMetrics("fns", 10, 20, 19.8, "force", True),
        ),
    )
    message = build_diagnostic_status(
        node_name="/hand", model="O30", active=True, health=health
    )
    values = {item.key: item.value for item in message.values}
    assert values["force_fn_requested_hz"] == "20"
    assert values["force_fns_requested_hz"] == "10"
    assert values["force_fn_query_hz"] == values["force_fns_query_hz"] == "20"
    assert (
        values["force_fn_query_channel"] == values["force_fns_query_channel"] == "force"
    )


def test_operational_health_maps_to_ok_without_other_sdk_state() -> None:
    status = build_diagnostic_status(
        node_name="/linkerbot_hand",
        model="L6",
        active=True,
        health=_operational_health(),
        verbose=True,
    )

    assert status.level == DiagnosticStatus.OK
    assert status.message == "operational"
    values = {item.key: item.value for item in status.values}
    assert values["connection_generation"] == "3"
    assert values["channel_angles_sequence"] == "17"
    assert values["channel_angles_achieved_hz"] == "99.5"
    assert values["channel_angles_completed_reads"] == "199"
    assert values["channel_angles_command_feedback_samples"] == "73"
    assert values["channel_angles_feedback_samples"] == "190"
    assert values["channel_angles_feedback_policy"] == "adaptive"
    assert values["channel_angles_origin"] == "device_response"


def test_repeated_sdk_errors_take_priority_over_stale_angles() -> None:
    health = _operational_health()
    angles = health.channels[0]
    health = replace(
        health,
        consecutive_errors=3,
        recent_error=ErrorInfo.from_exception(TransportError("bus offline")),
        channels=(
            replace(
                angles,
                data_age=replace(angles.data_age, stale=True),
            ),
        ),
    )

    status = build_diagnostic_status(
        node_name="/linkerbot_hand",
        model="L6",
        active=True,
        health=health,
    )

    assert status.level == DiagnosticStatus.ERROR
    assert status.message == "repeated SDK errors"
    values = {item.key: item.value for item in status.values}
    assert values["recent_error_code"] == "transport"
    assert values["recent_error_code"] == "transport"
    assert "recent_error_type" not in values


def test_inactive_lifecycle_is_reported_without_requiring_a_connection() -> None:
    status = build_diagnostic_status(
        node_name="/linkerbot_hand",
        model="L6",
        active=False,
        health=HealthStatus.initial(),
    )

    assert status.level == DiagnosticStatus.WARN
    assert status.message == "lifecycle node is inactive"


def test_paused_channel_remains_visible_after_other_channels_succeed():
    health = _operational_health()
    health = replace(health, channels=(replace(health.channels[0], paused=True),))
    status = build_diagnostic_status(
        node_name="/hand", model="L6", active=True, health=health
    )
    values = {item.key: item.value for item in status.values}
    assert status.level == DiagnosticStatus.WARN
    assert "paused" in status.message
    assert values["channel_angles_paused"] == "True"
    assert values["channel_angles_requested_hz"] == "100.0"
    assert values["transport_bus_errors"] == "none"
    health = replace(health, transport=replace(health.transport, bus_errors=19))
    status = build_diagnostic_status(
        node_name="/hand", model="L6", active=True, health=health
    )
    assert (
        next(v.value for v in status.values if v.key == "transport_bus_errors") == "19"
    )


def test_default_diagnostics_omit_unused_channels_and_historical_detail():
    health = _operational_health()
    summary = build_diagnostic_status(
        node_name="/hand", model="L6", active=True, health=health
    )
    detail = build_diagnostic_status(
        node_name="/hand", model="L6", active=True, health=health, verbose=True
    )
    values = {item.key: item.value for item in summary.values}
    assert summary.level == detail.level
    assert len(summary.values) < len(detail.values)
    assert values["connection_generation"] == "3"
    assert "channel_angles_sequence" not in values
    assert "channel_angles_achieved_hz" in values
    assert "transport_bus_errors" in values
    detail_values = {item.key: item.value for item in detail.values}
    for counter in ("tx_frames", "rx_frames", "tx_bytes", "rx_bytes"):
        key = f"transport_{counter}"
        assert values[key] == detail_values[key] == "0"
    assert "transport_pending_tx" not in values
    assert "transport_pending_tx" in detail_values
    idle = replace(
        health,
        channels=tuple(
            replace(c, requested_hz=0, timeouts=0, paused=False)
            for c in health.channels
        ),
    )
    status = build_diagnostic_status(
        node_name="/hand", model="L6", active=True, health=idle
    )
    assert not any(item.key.startswith("channel_") for item in status.values)


def test_angle_breakdown_and_effective_cap_match_in_both_diagnostic_modes():
    health = replace(
        _operational_health(),
        command_families=(
            CommandFamilyMetrics(
                CommandFamily.ANGLE_TARGET, dispatched=81, superseded=4
            ),
            CommandFamilyMetrics(
                CommandFamily.SPEED_SETTING, dispatched=9, superseded=2
            ),
        ),
    )
    expected = {
        "connection_generation": "10",
        "command_rate_hz": "725.5",
        "command_angle_target_dispatched": "81",
        "command_angle_target_superseded": "4",
        "channel_angles_completed_reads": "199",
        "channel_angles_command_feedback_samples": "73",
    }
    for verbose in (False, True):
        status = build_diagnostic_status(
            node_name="/hand",
            model="O30",
            active=True,
            health=health,
            command_rate_hz=725.5,
            generation_base=7,
            verbose=verbose,
        )
        values = {item.key: item.value for item in status.values}
        assert len(values) == len(status.values)
        assert expected.items() <= values.items()
        assert ("command_speed_setting_dispatched" in values) is verbose


def test_ros_current_failures_affect_status_but_cumulative_errors_do_not():
    from types import SimpleNamespace

    metrics = SimpleNamespace(
        latest_state_failed=True,
        latest_command_failed=False,
        latest_feedback_failed=False,
        last_error="publish failed",
    )
    status = build_diagnostic_status(
        node_name="/hand",
        model="L6",
        active=True,
        health=_operational_health(),
        driver_metrics=metrics,
    )
    assert status.level == DiagnosticStatus.WARN and "publish failed" in status.message
    metrics.latest_state_failed = False
    status = build_diagnostic_status(
        node_name="/hand",
        model="L6",
        active=True,
        health=_operational_health(),
        driver_metrics=metrics,
    )
    assert status.level == DiagnosticStatus.OK
