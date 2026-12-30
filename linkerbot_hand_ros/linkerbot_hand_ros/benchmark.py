"""Pure evaluation for equal-workload ROS angle and tactile benchmarks."""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from itertools import pairwise

from linkerbot_hand_msgs.msg import HandCommandStatus


@dataclass(frozen=True, slots=True)
class StateEvent:
    channel: str
    observed_at: float
    valid: bool
    stale: bool


@dataclass(frozen=True, slots=True)
class CommandEvent:
    observed_at: float
    client_id: int
    user_sequence: int
    publisher_at: float | None
    driver_received_at: float | None
    transition_at: float | None
    stage: int
    ack_support: int


@dataclass(frozen=True, slots=True)
class LatencyStats:
    sample_count: int
    p50_ms: float | None
    p95_ms: float | None
    p99_ms: float | None


@dataclass(slots=True)
class _CommandRecord:
    publisher_at: float | None
    driver_received_at: float | None
    ack_support: int
    transitions: dict[int, float | None]


@dataclass(frozen=True, slots=True)
class DiagnosticObservation:
    observed_at: float
    values: dict[str, str]

    def integer(self, key: str) -> int | None:
        value = self.values.get(key)
        if value is None:
            return None
        try:
            return int(value)
        except ValueError:
            return None


@dataclass(frozen=True, slots=True)
class BenchmarkMeasurements:
    client_id: int
    requested_angle_hz: float
    requested_tactile_hz: float
    angle_feedback_policy: str
    started_at: float
    ended_at: float
    sent_at: tuple[float, ...]
    state_events: tuple[StateEvent, ...]
    command_events: tuple[CommandEvent, ...]
    start_diagnostic: DiagnosticObservation | None
    measurement_end_diagnostic: DiagnosticObservation | None
    end_diagnostic: DiagnosticObservation | None
    diagnostics: tuple[DiagnosticObservation, ...] = ()
    diagnostic_period_s: float = 1.0
    requested_duration_s: float | None = None
    interruption_reason: str | None = None


@dataclass(frozen=True, slots=True)
class BenchmarkResult:
    requested_angle_hz: float
    requested_tactile_hz: float
    passed: bool
    command_publish_hz: float
    command_received_hz: float
    command_accepted_hz: float
    command_terminal_hz: float
    command_dispatch_hz: float
    angle_feedback_hz: float | None
    angle_command_feedback_hz: float | None
    angle_read_completion_hz: float | None
    angle_cache_update_hz: float | None
    angle_ros_publish_hz: float | None
    tactile_read_completion_hz: float | None
    tactile_cache_update_hz: float | None
    tactile_ros_publish_hz: float | None
    normal_force_resultant_cache_update_hz: float | None
    normal_force_resultant_ros_publish_hz: float | None
    command_interval_p95_ms: float | None
    publish_to_receive_latency: LatencyStats
    receive_to_accept_latency: LatencyStats
    accept_to_dispatch_latency: LatencyStats
    publish_to_dispatch_latency: LatencyStats
    failed_commands: int
    superseded_commands: int
    reasons: tuple[str, ...]
    bus_error_delta: int | None = None
    interrupted: bool = False
    superseded_ratio: float | None = None


def evaluate_measurements(
    measurements: BenchmarkMeasurements,
    *,
    minimum_ratio: float = 0.9,
) -> BenchmarkResult:
    """Evaluate independent SDK acquisition counters and ROS receptions."""

    duration = measurements.ended_at - measurements.started_at
    if duration <= 0:
        raise ValueError("benchmark duration must be positive")
    requested_duration = measurements.requested_duration_s
    if requested_duration is not None and (
        not math.isfinite(requested_duration) or requested_duration <= 0
    ):
        raise ValueError("requested_duration_s must be positive and finite")
    if (
        not math.isfinite(measurements.diagnostic_period_s)
        or measurements.diagnostic_period_s <= 0
    ):
        raise ValueError("diagnostic_period_s must be positive and finite")
    if not 0 < minimum_ratio <= 1:
        raise ValueError("minimum_ratio must be within (0, 1]")
    if type(measurements.client_id) is not int or measurements.client_id <= 0:
        raise ValueError("benchmark client_id must be a positive int")
    feedback_policy = measurements.angle_feedback_policy
    if feedback_policy not in {
        "query_only",
        "command_feedback_only",
        "adaptive",
    }:
        raise ValueError("benchmark angle feedback policy is invalid")
    publish_hz = len(measurements.sent_at) / duration
    own_events = tuple(
        event
        for event in measurements.command_events
        if event.client_id == measurements.client_id
    )
    records = tuple(_command_records(own_events).values())
    received = tuple(
        record for record in records if record.driver_received_at is not None
    )
    accepted = tuple(
        record
        for record in records
        if HandCommandStatus.STAGE_ACCEPTED in record.transitions
    )
    dispatched = tuple(
        record
        for record in records
        if HandCommandStatus.STAGE_DISPATCHED in record.transitions
    )
    terminal = tuple(record for record in records if _is_protocol_terminal(record))
    received_hz = len(received) / duration
    accepted_hz = len(accepted) / duration
    dispatched_hz = len(dispatched) / duration
    terminal_hz = len(terminal) / duration
    failed = sum(
        HandCommandStatus.STAGE_FAILED in record.transitions for record in records
    )
    superseded = sum(
        HandCommandStatus.STAGE_SUPERSEDED in record.transitions for record in records
    )
    superseded_ratio = superseded / len(accepted) if accepted else None
    publish_to_receive, invalid_publish_to_receive = _latency_stats(
        (record.publisher_at, record.driver_received_at) for record in received
    )
    receive_to_accept, invalid_receive_to_accept = _latency_stats(
        (
            record.driver_received_at,
            record.transitions[HandCommandStatus.STAGE_ACCEPTED],
        )
        for record in accepted
    )
    accept_to_dispatch, invalid_accept_to_dispatch = _latency_stats(
        (
            record.transitions.get(HandCommandStatus.STAGE_ACCEPTED),
            record.transitions[HandCommandStatus.STAGE_DISPATCHED],
        )
        for record in dispatched
    )
    publish_to_dispatch, invalid_publish_to_dispatch = _latency_stats(
        (
            record.publisher_at,
            record.transitions[HandCommandStatus.STAGE_DISPATCHED],
        )
        for record in dispatched
    )
    angle_publish_hz = _state_rate(measurements, "angles")
    tactile_publish_hz = _state_rate(measurements, "tactile")
    resultant_publish_hz = _state_rate(measurements, "normal_force_resultant")
    angle_cache_hz = _diagnostic_counter_rate(
        measurements,
        "channel_angles_sequence",
    )
    tactile_cache_hz = (
        _diagnostic_counter_rate(
            measurements,
            "channel_force_sequence",
        )
        if measurements.requested_tactile_hz > 0
        else None
    )
    resultant_cache_hz = _force_field_cache_rate(measurements, "fns")
    angle_read_hz = _diagnostic_counter_rate(
        measurements,
        "channel_angles_completed_reads",
    )
    angle_command_feedback_hz = _diagnostic_counter_rate(
        measurements,
        "channel_angles_command_feedback_samples",
    )
    angle_feedback_hz = _diagnostic_counter_rate(
        measurements,
        "channel_angles_feedback_samples",
    )
    tactile_read_hz = (
        _diagnostic_counter_rate(
            measurements,
            "channel_force_completed_reads",
        )
        if measurements.requested_tactile_hz > 0
        else None
    )
    reasons: list[str] = []
    interrupted = measurements.interruption_reason is not None
    if measurements.interruption_reason is not None:
        reasons.append(measurements.interruption_reason)
    if requested_duration is not None and duration + 1e-9 < requested_duration:
        interrupted = True
        reasons.append(
            f"测量窗口未完成: 实际 {duration:.6f} 秒，要求 {requested_duration:g} 秒"
        )
    minimum_angle = measurements.requested_angle_hz * minimum_ratio
    if publish_hz < minimum_angle:
        reasons.append(f"命令发布频率 {publish_hz:.2f} Hz 低于 {minimum_angle:.2f} Hz")
    if received_hz < minimum_angle:
        reasons.append(
            f"驱动收到命令频率 {received_hz:.2f} Hz 低于 {minimum_angle:.2f} Hz"
        )
    if accepted_hz < minimum_angle:
        reasons.append(
            f"SDK ACCEPTED 频率 {accepted_hz:.2f} Hz 低于 {minimum_angle:.2f} Hz"
        )
    if terminal_hz < minimum_angle:
        reasons.append(
            f"命令协议终态频率 {terminal_hz:.2f} Hz 低于 {minimum_angle:.2f} Hz"
        )
    if dispatched_hz < minimum_angle:
        reasons.append(
            f"命令实际下发频率 {dispatched_hz:.2f} Hz 低于 {minimum_angle:.2f} Hz"
        )
    _append_rate_failure(
        reasons,
        "角度有效反馈频率",
        angle_feedback_hz,
        minimum_angle,
    )
    if feedback_policy == "query_only":
        _append_rate_failure(
            reasons,
            "角度主动查询完成频率",
            angle_read_hz,
            minimum_angle,
        )
    elif feedback_policy == "command_feedback_only":
        _append_rate_failure(
            reasons,
            "角度命令回显频率",
            angle_command_feedback_hz,
            minimum_angle,
        )
    _append_rate_failure(
        reasons,
        "角度缓存更新频率",
        angle_cache_hz,
        minimum_angle,
    )
    _append_rate_failure(
        reasons,
        "角度 ROS 发布频率",
        angle_publish_hz,
        minimum_angle,
    )
    if measurements.requested_tactile_hz > 0:
        minimum_tactile = measurements.requested_tactile_hz * minimum_ratio
        _append_rate_failure(
            reasons,
            "完整触觉读取完成频率",
            tactile_read_hz,
            minimum_tactile,
        )
        _append_rate_failure(
            reasons,
            "完整触觉缓存更新频率",
            tactile_cache_hz,
            minimum_tactile,
        )
        _append_rate_failure(
            reasons,
            "完整触觉 ROS 发布频率",
            tactile_publish_hz,
            minimum_tactile,
        )
    if failed:
        reasons.append(f"存在 {failed} 个 FAILED 命令")
    if superseded_ratio is not None and superseded_ratio > 0.01:
        reasons.append(
            f"SUPERSEDED 命令覆盖率 {superseded_ratio:.4%} "
            f"({superseded}/{len(accepted)}) 超过 1%"
        )
    for label, invalid in (
        ("发布到驱动接收", invalid_publish_to_receive),
        ("驱动接收到 SDK 接受", invalid_receive_to_accept),
        ("SDK 接受到实际下发", invalid_accept_to_dispatch),
        ("发布到实际下发", invalid_publish_to_dispatch),
    ):
        if invalid:
            reasons.append(f"{label}延迟存在 {invalid} 个缺失或倒序样本")
    connection_failed = _append_health_failures(measurements, reasons)
    return BenchmarkResult(
        requested_angle_hz=measurements.requested_angle_hz,
        requested_tactile_hz=measurements.requested_tactile_hz,
        passed=not reasons,
        command_publish_hz=publish_hz,
        command_received_hz=received_hz,
        command_accepted_hz=accepted_hz,
        command_terminal_hz=terminal_hz,
        command_dispatch_hz=dispatched_hz,
        angle_feedback_hz=angle_feedback_hz,
        angle_command_feedback_hz=angle_command_feedback_hz,
        angle_read_completion_hz=angle_read_hz,
        angle_cache_update_hz=angle_cache_hz,
        angle_ros_publish_hz=angle_publish_hz,
        tactile_read_completion_hz=tactile_read_hz,
        tactile_cache_update_hz=tactile_cache_hz,
        tactile_ros_publish_hz=tactile_publish_hz,
        normal_force_resultant_cache_update_hz=resultant_cache_hz,
        normal_force_resultant_ros_publish_hz=resultant_publish_hz,
        command_interval_p95_ms=_interval_p95_ms(measurements.sent_at),
        publish_to_receive_latency=publish_to_receive,
        receive_to_accept_latency=receive_to_accept,
        accept_to_dispatch_latency=accept_to_dispatch,
        publish_to_dispatch_latency=publish_to_dispatch,
        failed_commands=failed,
        superseded_commands=superseded,
        superseded_ratio=superseded_ratio,
        reasons=tuple(reasons),
        interrupted=interrupted or connection_failed,
        bus_error_delta=(
            _counter_delta(
                measurements.start_diagnostic,
                measurements.end_diagnostic,
                "transport_bus_errors",
            )
            if measurements.start_diagnostic is not None
            and measurements.end_diagnostic is not None
            else None
        ),
    )


def _is_protocol_terminal(record: _CommandRecord) -> bool:
    stages = record.transitions
    return bool(
        stages.keys()
        & {
            HandCommandStatus.STAGE_ACKNOWLEDGED,
            HandCommandStatus.STAGE_FAILED,
            HandCommandStatus.STAGE_SUPERSEDED,
        }
    ) or (
        HandCommandStatus.STAGE_DISPATCHED in stages
        and record.ack_support == HandCommandStatus.ACK_UNSUPPORTED
    )


def _command_records(
    events: tuple[CommandEvent, ...],
) -> dict[tuple[int, int], _CommandRecord]:
    records: dict[tuple[int, int], _CommandRecord] = {}
    for event in events:
        key = (event.client_id, event.user_sequence)
        record = records.get(key)
        if record is None:
            record = _CommandRecord(
                publisher_at=event.publisher_at,
                driver_received_at=event.driver_received_at,
                ack_support=event.ack_support,
                transitions={},
            )
            records[key] = record
        else:
            record.publisher_at = _earliest(record.publisher_at, event.publisher_at)
            record.driver_received_at = _earliest(
                record.driver_received_at,
                event.driver_received_at,
            )
        existing = record.transitions.get(event.stage)
        record.transitions[event.stage] = _earliest(existing, event.transition_at)
    return records


def _earliest(first: float | None, second: float | None) -> float | None:
    if first is None:
        return second
    if second is None:
        return first
    return min(first, second)


def _state_rate(measurements: BenchmarkMeasurements, channel: str) -> float | None:
    valid = tuple(
        event
        for event in measurements.state_events
        if event.channel == channel
        and event.valid
        and not event.stale
        and measurements.started_at <= event.observed_at < measurements.ended_at
    )
    if not valid:
        return None
    return len(valid) / (measurements.ended_at - measurements.started_at)


def _force_field_cache_rate(
    measurements: BenchmarkMeasurements, name: str
) -> float | None:
    start, end = measurements.start_diagnostic, measurements.measurement_end_diagnostic
    if start is None or end is None:
        return None
    channel = start.values.get(f"force_{name}_query_channel")
    if (
        not channel
        or channel == "none"
        or channel != end.values.get(f"force_{name}_query_channel")
    ):
        return None
    return _diagnostic_counter_rate(measurements, f"channel_{channel}_sequence")


def _diagnostic_window(
    measurements: BenchmarkMeasurements,
    end: DiagnosticObservation | None,
) -> tuple[DiagnosticObservation, ...]:
    start = measurements.start_diagnostic
    if start is None or end is None:
        return ()
    return tuple(
        sorted(
            (
                start,
                end,
                *(
                    observation
                    for observation in (
                        measurements.measurement_end_diagnostic,
                        *measurements.diagnostics,
                    )
                    if observation is not None
                    and start.observed_at <= observation.observed_at <= end.observed_at
                ),
            ),
            key=lambda observation: observation.observed_at,
        )
    )


def _diagnostic_coverage_error(measurements: BenchmarkMeasurements) -> str | None:
    start = measurements.start_diagnostic
    end = measurements.measurement_end_diagnostic
    if start is None or end is None:
        return "缺少覆盖测量窗口的 health diagnostics"
    period = measurements.diagnostic_period_s
    boundary_slack = period * 1.5 + 0.05
    if not 0 <= measurements.started_at - start.observed_at <= boundary_slack:
        return "起始 health diagnostics 未覆盖本轮测量窗口"
    if not 0 <= measurements.ended_at - end.observed_at <= boundary_slack:
        return "结束 health diagnostics 已过期，未覆盖本轮测量窗口"
    observations = _diagnostic_window(measurements, end)
    if end.observed_at <= start.observed_at:
        return "测量窗口内缺少新的 health diagnostics"
    if any(
        later.observed_at - earlier.observed_at > 2 * period + 0.05
        for earlier, later in pairwise(observations)
    ):
        return "测量窗口内 health diagnostics 长时间中断"
    return None


def _diagnostic_counter_rate(
    measurements: BenchmarkMeasurements,
    key: str,
) -> float | None:
    if _diagnostic_coverage_error(measurements) is not None:
        return None
    observations = _diagnostic_window(
        measurements, measurements.measurement_end_diagnostic
    )
    if len(observations) < 2:
        return None
    elapsed = observations[-1].observed_at - observations[0].observed_at
    deltas = [_counter_delta(start, end, key) for start, end in pairwise(observations)]
    if elapsed <= 0 or any(delta is None for delta in deltas):
        return None
    return sum(delta for delta in deltas if delta is not None) / elapsed


def _append_rate_failure(
    reasons: list[str],
    label: str,
    value: float | None,
    minimum: float,
) -> None:
    if value is not None and value >= minimum:
        return
    actual = "unknown" if value is None else f"{value:.2f} Hz"
    reasons.append(f"{label} {actual} 低于 {minimum:.2f} Hz")


def _connection_failure_reason(
    observation: DiagnosticObservation,
    generation: str | None,
) -> str | None:
    values = observation.values
    if values.get("connected", "").lower() != "true":
        return "测试期间设备连接断开或状态未知"
    state = values.get("connection_state")
    if state is not None and state.lower() != "connected":
        return f"测试期间设备连接状态为 {state}"
    if generation is None or values.get("connection_generation") is None:
        return "诊断中缺少 connection_generation，本轮无法验证"
    if values["connection_generation"] != generation:
        return "测试期间 health 连接代次发生变化"
    return None


def _append_health_failures(
    measurements: BenchmarkMeasurements,
    reasons: list[str],
) -> bool:
    coverage_error = _diagnostic_coverage_error(measurements)
    if coverage_error is not None:
        reasons.append(coverage_error)
    start = measurements.start_diagnostic
    measurement_end = measurements.measurement_end_diagnostic
    end = measurements.end_diagnostic
    if start is None or measurement_end is None or end is None:
        reasons.append("缺少测试起止 health diagnostics")
        return True
    observations = _diagnostic_window(measurements, end)
    connection_failures = tuple(
        dict.fromkeys(
            reason
            for observation in observations
            if (
                reason := _connection_failure_reason(
                    observation, start.values.get("connection_generation")
                )
            )
            is not None
        )
    )
    reasons.extend(reason for reason in connection_failures if reason not in reasons)
    counter_keys = [
        "channel_angles_sequence",
        "channel_angles_completed_reads",
        "channel_angles_command_feedback_samples",
        "channel_angles_feedback_samples",
    ]
    if measurements.requested_tactile_hz > 0:
        counter_keys.extend(("channel_force_sequence", "channel_force_completed_reads"))
    resultant_channel = measurement_end.values.get("force_fns_query_channel")
    if resultant_channel and resultant_channel != "none":
        counter_keys.append(f"channel_{resultant_channel}_sequence")
    for key in dict.fromkeys(counter_keys):
        if any(
            _counter_delta(earlier, later, key) is None
            for earlier, later in pairwise(observations)
        ):
            reasons.append(f"诊断中缺少、重置或跨连接 {key}，本轮无法验证")
    feedback_policy = measurement_end.values.get("channel_angles_feedback_policy")
    if feedback_policy != measurements.angle_feedback_policy:
        reasons.append(
            "角度反馈策略不匹配: "
            f"期望 {measurements.angle_feedback_policy}, 实际 {feedback_policy or 'unknown'}"
        )
    pending = end.integer("pending_commands")
    if pending is None:
        reasons.append("诊断中缺少 pending_commands")
    elif pending:
        reasons.append(f"测试结束仍有 {pending} 个待发送命令")
    consecutive_errors = end.integer("consecutive_errors")
    if consecutive_errors is None:
        reasons.append("诊断中缺少 consecutive_errors")
    elif consecutive_errors:
        reasons.append(f"连续 SDK 错误当前为 {consecutive_errors}")
    for key, label in (
        ("transport_dropped_frames", "transport 丢帧"),
        ("transport_route_misses", "transport 路由丢失"),
        ("channel_angles_timeouts", "角度事务超时"),
    ):
        delta = _counter_delta(start, end, key)
        if delta is None:
            reasons.append(f"诊断中缺少或重置 {key}")
        elif delta:
            reasons.append(f"{label}增加 {delta}")
    bus_start = start.integer("transport_bus_errors")
    bus_end = end.integer("transport_bus_errors")
    if bus_start is not None and bus_end is not None:
        if bus_end < bus_start:
            reasons.append("测试期间 CAN 总线错误计数重置，本项无法验证")
        elif bus_end > bus_start:
            reasons.append(f"CAN 总线错误增加 {bus_end - bus_start}")
    if measurements.requested_tactile_hz > 0:
        delta = _counter_delta(start, end, "channel_force_timeouts")
        if delta is None:
            reasons.append("诊断中缺少或重置 channel_force_timeouts")
        elif delta:
            reasons.append(f"触觉事务超时增加 {delta}")
    return bool(connection_failures)


def _counter_delta(
    start: DiagnosticObservation,
    end: DiagnosticObservation,
    key: str,
) -> int | None:
    generation = start.integer("connection_generation")
    if generation is None or generation != end.integer("connection_generation"):
        return None
    start_value = start.integer(key)
    end_value = end.integer(key)
    if (
        start_value is None
        or end_value is None
        or start_value < 0
        or end_value < start_value
    ):
        return None
    return end_value - start_value


def _interval_p95_ms(timestamps: tuple[float, ...]) -> float | None:
    intervals = sorted(later - earlier for earlier, later in pairwise(timestamps))
    if not intervals:
        return None
    index = max(0, math.ceil(len(intervals) * 0.95) - 1)
    return intervals[index] * 1000


def _latency_stats(
    timestamps: Iterable[tuple[float | None, float | None]],
) -> tuple[LatencyStats, int]:
    values_ms: list[float] = []
    invalid = 0
    for started_at, ended_at in timestamps:
        if started_at is None or ended_at is None or ended_at < started_at:
            invalid += 1
            continue
        values_ms.append((ended_at - started_at) * 1000)
    values_ms.sort()
    return (
        LatencyStats(
            sample_count=len(values_ms),
            p50_ms=_percentile(values_ms, 0.50),
            p95_ms=_percentile(values_ms, 0.95),
            p99_ms=_percentile(values_ms, 0.99),
        ),
        invalid,
    )


def _percentile(values: list[float], ratio: float) -> float | None:
    if not values:
        return None
    index = max(0, math.ceil(len(values) * ratio) - 1)
    return values[index]


__all__ = [
    "BenchmarkMeasurements",
    "BenchmarkResult",
    "CommandEvent",
    "DiagnosticObservation",
    "LatencyStats",
    "StateEvent",
    "evaluate_measurements",
]
