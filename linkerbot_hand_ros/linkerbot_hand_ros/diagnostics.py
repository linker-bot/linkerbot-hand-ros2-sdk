"""Pure mapping from zero-I/O SDK health to ROS diagnostics."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from linkerbot_hand import (
    CommandFamily,
    ConnectionState,
    HealthStatus,
    TransportMetrics,
)


def _transport_counters(transport: TransportMetrics) -> list[KeyValue]:
    """Channel totals used by the Web console in both diagnostic modes."""
    return [
        _value("transport_tx_frames", transport.tx_frames),
        _value("transport_rx_frames", transport.rx_frames),
        _value("transport_tx_bytes", transport.tx_bytes),
        _value("transport_rx_bytes", transport.rx_bytes),
        _value("transport_dropped_frames", transport.dropped_frames),
        _value("transport_route_misses", transport.route_misses),
        _value("transport_bus_errors", transport.bus_errors),
    ]


def build_diagnostic_status(
    *,
    node_name: str,
    model: str,
    active: bool,
    health: HealthStatus,
    verbose: bool = False,
    driver_metrics=None,
    generation_base: int = 0,
    command_rate_hz: float | None = None,
) -> DiagnosticStatus:
    """Default to current health and active rates; full counters are opt-in."""
    if verbose:
        status = _build_verbose_status(
            node_name=node_name,
            model=model,
            active=active,
            health=health,
            generation_base=generation_base,
        )
    else:
        level, message = _level_and_message(active=active, health=health)
        status = DiagnosticStatus(
            name=f"{node_name}: hand_driver",
            hardware_id=model,
            level=level,
            message=message,
        )
        status.values = [
            _value("connected", health.connected),
            _value("connection_state", health.connection_state.value),
            _value(
                "connection_generation", generation_base + health.connection_generation
            ),
            _value("identity_verified", health.identity_verified),
            _value("polling_active", health.polling_active),
            _value("consecutive_errors", health.consecutive_errors),
            *_transport_counters(health.transport),
        ]
        if health.recent_error is not None and (
            health.consecutive_errors or any(c.paused for c in health.channels)
        ):
            status.values.extend(
                (
                    _value("recent_error_code", health.recent_error.code.value),
                    _value("recent_error_message", health.recent_error.message),
                )
            )
        # A command may still be dispatched with angle polling turned off.
        for metrics in health.command_families:
            if metrics.family is CommandFamily.ANGLE_TARGET:
                status.values.extend(
                    (
                        _value("command_angle_target_dispatched", metrics.dispatched),
                        _value("command_angle_target_superseded", metrics.superseded),
                    )
                )
        for channel in health.channels:
            if not (channel.requested_hz or channel.paused or channel.timeouts):
                continue
            prefix = f"channel_{channel.channel}"
            status.values.extend(
                _value(f"{prefix}_{name}", getattr(channel, name))
                for name in (
                    "requested_hz",
                    "achieved_hz",
                    "timeouts",
                    "missed_deadlines",
                    "paused",
                )
            )
            if channel.channel == "angles":
                status.values.extend(
                    (
                        _value(
                            "channel_angles_completed_reads", channel.completed_reads
                        ),
                        _value(
                            "channel_angles_command_feedback_samples",
                            channel.command_feedback_samples,
                        ),
                    )
                )
        for field in health.force_fields:
            if not field.requested_hz:
                continue
            status.values.extend(
                _value(f"force_{field.field}_{name}", getattr(field, name))
                for name in ("requested_hz", "query_hz", "achieved_hz", "query_channel")
            )
    if command_rate_hz is not None:
        status.values.append(_value("command_rate_hz", command_rate_hz))
    if driver_metrics is not None:
        failed = (
            driver_metrics.latest_state_failed
            or driver_metrics.latest_command_failed
            or driver_metrics.latest_feedback_failed
        )
        if failed:
            status.level = max(status.level, DiagnosticStatus.WARN)
            status.message = "ROS operation failed: " + driver_metrics.last_error
            status.values.append(_value("ros_error", driver_metrics.last_error))
        if verbose:
            status.values.extend(
                _value(f"ros_{name}", getattr(driver_metrics, name))
                for name in (
                    "state_successes",
                    "state_errors",
                    "command_successes",
                    "command_errors",
                    "feedback_errors",
                )
            )
    return status


def _build_verbose_status(
    *,
    node_name: str,
    model: str,
    active: bool,
    health: HealthStatus,
    generation_base: int,
) -> DiagnosticStatus:
    """Build one diagnostic status using only the cached health contract."""

    status = DiagnosticStatus()
    status.name = f"{node_name}: hand_driver"
    status.hardware_id = model
    status.level, status.message = _level_and_message(active=active, health=health)
    recent_error = health.recent_error
    status.values = [
        _value("model", model),
        _value("lifecycle_state", health.lifecycle_state.value),
        _value("connection_state", health.connection_state.value),
        _value("connected", health.connected),
        _value("polling_active", health.polling_active),
        _value("identity_verified", health.identity_verified),
        _value("connection_generation", generation_base + health.connection_generation),
        _value("reconnect_count", health.reconnect_count),
        _value("consecutive_errors", health.consecutive_errors),
        _value("pending_commands", health.pending_commands),
        _value("superseded_commands", health.superseded_commands),
        _value("discrete_queue_depth", health.discrete_queue_depth),
        _value("last_successful_send_at", health.last_successful_send_at),
        _value("last_successful_receive_at", health.last_successful_receive_at),
        _value(
            "last_successful_transaction_at",
            health.last_successful_transaction_at,
        ),
        _value(
            "recent_error_code",
            "none" if recent_error is None else recent_error.code.value,
        ),
        _value(
            "recent_error_type",
            "none" if recent_error is None else recent_error.error_type,
        ),
        _value(
            "recent_error_message",
            "" if recent_error is None else recent_error.message,
        ),
        _value("transaction_count", health.transaction_latency.count),
        _value("transaction_p50_s", health.transaction_latency.p50_s),
        _value("transaction_p95_s", health.transaction_latency.p95_s),
        _value("transaction_p99_s", health.transaction_latency.p99_s),
        *_transport_counters(health.transport),
        _value("transport_pending_tx", health.transport.pending_tx),
        _value("transport_pending_rx", health.transport.pending_rx),
        _value(
            "transport_estimated_utilization",
            health.transport.estimated_utilization,
        ),
    ]
    for metrics in health.command_families:
        prefix = f"command_{metrics.family.value}"
        status.values.extend(
            (
                _value(f"{prefix}_pending", metrics.pending),
                _value(f"{prefix}_accepted", metrics.accepted),
                _value(f"{prefix}_dispatched", metrics.dispatched),
                _value(f"{prefix}_acknowledged", metrics.acknowledged),
                _value(f"{prefix}_failed", metrics.failed),
                _value(f"{prefix}_superseded", metrics.superseded),
            )
        )
    for channel in health.channels:
        prefix = f"channel_{channel.channel}"
        age = channel.data_age
        status.values.extend(
            (
                _value(f"{prefix}_requested_hz", channel.requested_hz),
                _value(f"{prefix}_achieved_hz", channel.achieved_hz),
                _value(f"{prefix}_completed_reads", channel.completed_reads),
                _value(
                    f"{prefix}_command_feedback_samples",
                    channel.command_feedback_samples,
                ),
                _value(f"{prefix}_feedback_samples", channel.feedback_samples),
                _value(
                    f"{prefix}_feedback_policy",
                    (
                        "none"
                        if channel.feedback_policy is None
                        else channel.feedback_policy.value
                    ),
                ),
                _value(f"{prefix}_missed_deadlines", channel.missed_deadlines),
                _value(f"{prefix}_timeouts", channel.timeouts),
                _value(f"{prefix}_paused", channel.paused),
                _value(f"{prefix}_age_s", age.age_s),
                _value(f"{prefix}_valid", age.valid),
                _value(f"{prefix}_stale", age.stale),
                _value(f"{prefix}_sequence", age.sequence),
                _value(
                    f"{prefix}_generation",
                    generation_base + age.connection_generation
                    if age.connection_generation
                    else 0,
                ),
                _value(f"{prefix}_origin", age.origin.value),
            )
        )
    for field in health.force_fields:
        prefix = f"force_{field.field}"
        status.values.extend(
            (
                _value(f"{prefix}_requested_hz", field.requested_hz),
                _value(f"{prefix}_query_hz", field.query_hz),
                _value(f"{prefix}_achieved_hz", field.achieved_hz),
                _value(f"{prefix}_query_channel", field.query_channel),
                _value(f"{prefix}_supported", field.supported),
            )
        )
    return status


def _level_and_message(
    *,
    active: bool,
    health: HealthStatus,
) -> tuple[int, str]:
    if not active:
        return DiagnosticStatus.WARN, "lifecycle node is inactive"
    if health.connection_state is ConnectionState.RECONNECTING:
        return DiagnosticStatus.WARN, "SDK is reconnecting"
    if not health.connected:
        return (
            DiagnosticStatus.ERROR,
            f"SDK connection is {health.connection_state.value}",
        )
    if not health.identity_verified:
        return DiagnosticStatus.ERROR, "device identity is not verified"
    if health.consecutive_errors >= 3:
        return DiagnosticStatus.ERROR, "repeated SDK errors"
    if health.consecutive_errors:
        return DiagnosticStatus.WARN, "latest SDK operation failed"
    if any(channel.paused for channel in health.channels):
        return (
            DiagnosticStatus.WARN,
            "SDK polling channel paused after repeated failures",
        )
    angles = next(
        (
            channel.data_age
            for channel in health.channels
            if channel.channel == "angles"
        ),
        None,
    )
    if angles is None or not angles.valid:
        return DiagnosticStatus.WARN, "waiting for first valid angle sample"
    if angles.stale:
        return DiagnosticStatus.WARN, "cached angle state is stale"
    return DiagnosticStatus.OK, "operational"


def _value(key: str, value: object) -> KeyValue:
    return KeyValue(key=key, value="none" if value is None else str(value))


__all__ = ["build_diagnostic_status"]


def build_fault_diagnostics(
    *,
    node_name,
    model,
    snapshot,
    capabilities,
    health,
    force_stale=False,
    verbose=False,
):
    """Publish decoded faults only, using standard diagnostics and original stamp."""
    from linkerbot_hand import TelemetrySemantic, describe_fault

    sample = None if snapshot is None else snapshot.fault_statuses
    capability = capabilities.telemetry_channel(TelemetrySemantic.FAULTS)
    if capability is None:
        return []
    age = next(
        (
            channel.data_age
            for channel in health.channels
            if channel.channel == "faults"
        ),
        None,
    )
    stale = (
        force_stale
        or sample is None
        or age is None
        or not age.valid
        or age.stale
        or age.sequence != sample.meta.sequence
        or age.connection_generation != snapshot.connection_generation
    )
    values = []
    codes = []
    if sample is not None:
        for name, faults in zip(
            capability.channels, sample.fault_statuses, strict=True
        ):
            codes.extend(faults)
            if faults:
                values.append(
                    _value(
                        name,
                        "; ".join(f"{code}: {describe_fault(code)}" for code in faults),
                    )
                )
        if verbose:
            values.append(_value("sequence", sample.meta.sequence))
        values.extend(
            (
                _value("collected_at.sec", sample.meta.collected_at.sec),
                _value("collected_at.nanosec", sample.meta.collected_at.nanosec),
            )
        )
    return [
        DiagnosticStatus(
            name=f"{node_name}: faults",
            hardware_id=model,
            level=DiagnosticStatus.STALE
            if stale
            else DiagnosticStatus.ERROR
            if codes
            else DiagnosticStatus.OK,
            message="故障样本未获取或已过期"
            if stale
            else "设备报告故障"
            if codes
            else "无设备故障",
            values=values,
        )
    ]
