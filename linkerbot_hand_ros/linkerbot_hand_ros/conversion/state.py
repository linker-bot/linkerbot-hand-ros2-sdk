"""Minimal raw state projections, with one output per tactile quantity."""

from __future__ import annotations

from math import prod

# Conversion only needs the raw/meta protocol, not a second registry of SDK types.
from typing import Protocol

from linkerbot_hand import (
    AngleSample,
    FaultSample,
    ForceFieldSample,
    SampleMeta,
    ValidationError,
)
from linkerbot_hand.capabilities.types import DeviceCapabilities, TelemetryCapability
from std_msgs.msg import Header

from linkerbot_hand_msgs import msg as ros_messages


class RawVectorSample(Protocol):
    raw: tuple[int | float, ...]
    meta: SampleMeta
    unit: str | None


def angle_sample_to_message(
    sample: AngleSample,
    capabilities: DeviceCapabilities,
    *,
    connection_generation: int = 0,
    ros_now_ns: int | None = None,
):
    message = make_angle_message(capabilities)
    update_angle_message(
        message, sample, capabilities, connection_generation=connection_generation
    )
    return message


def make_angle_message(capabilities: DeviceCapabilities):
    return ros_messages.HandJointState(
        raw=[0.0] * len(capabilities.joints),
    )


def update_angle_message(
    message,
    sample: AngleSample,
    capabilities: DeviceCapabilities,
    *,
    connection_generation: int = 0,
    ros_now_ns: int | None = None,
):
    if len(sample.raw) != len(capabilities.joints) or len(message.raw) != len(
        sample.raw
    ):
        raise ValidationError("angle sample shape does not match capabilities")
    for index, value in enumerate(sample.raw):
        message.raw[index] = float(value)
    message.unit = sample.unit or ""
    message.header.stamp.sec = sample.meta.collected_at.sec
    message.header.stamp.nanosec = sample.meta.collected_at.nanosec


def sample_header(meta: SampleMeta) -> Header:
    header = Header()
    header.stamp.sec = meta.collected_at.sec
    header.stamp.nanosec = meta.collected_at.nanosec
    return header


def fault_state_to_message(
    sample: FaultSample, names: tuple[str, ...]
) -> ros_messages.HandFaultState:
    """Preserve each decoded condition and its SDK explanation, including unknowns."""
    return ros_messages.HandFaultState(
        header=sample_header(sample.meta),
        joints=[
            ros_messages.HandJointFault(
                joint_name=name, codes=list(codes), descriptions=list(descriptions)
            )
            for name, codes, descriptions in zip(
                names, sample.fault_statuses, sample.descriptions, strict=True
            )
        ],
    )


def state_telemetry_to_message(
    sample: RawVectorSample,
    capability: TelemetryCapability,
) -> ros_messages.HandStateTelemetry:
    if len(sample.raw) != prod(capability.shape):
        raise ValidationError("telemetry sample shape does not match capabilities")
    return ros_messages.HandStateTelemetry(
        header=sample_header(sample.meta),
        unit=sample.unit or "",
        raw=[float(value) for value in sample.raw],
    )


def force_field_to_message(
    sample: ForceFieldSample,
    *,
    layout: tuple[tuple[int, ...], ...] = (),
    transpose: bool = False,
):
    xyz = sample.name == "xyz"
    if len(sample.units) != len(sample.raw):
        raise ValidationError("force units must match sensor slots")
    fields = ["x", "y", "z"] if xyz else [sample.name]
    flat = [value for row in layout for value in row]
    point_count = sum(flat)
    counts = {len(points) for points in sample.raw if points}
    if layout and counts <= {point_count}:
        rows, cols = len(layout), len(layout[0])
        order = range(point_count)
        if xyz:
            rows, cols = len(fields), point_count
        elif transpose:
            order = [r * cols + c for c in range(cols) for r in range(rows)]
            flat = [flat[i] for i in order]
            rows, cols = cols, rows
    else:
        rows = cols = 1 if not xyz and counts == {1} else 0
        flat = []
        order = None
    sensors = []
    for index, points in enumerate(sample.raw):
        mask = None if sample.valid_values is None else sample.valid_values[index]
        raw = []
        if points:
            raw = [
                float(point[axis] if xyz else point)
                if mask is None or mask[i]
                else float("nan")
                for axis in range(len(fields))
                for i in (order if order is not None else range(len(points)))
                for point in (points[i],)
            ]
        sensors.append(
            ros_messages.ForceSensorValue(
                raw=raw,
            )
        )
    return ros_messages.HandForceField(
        header=sample_header(sample.meta),
        rows=rows,
        cols=cols,
        units=[unit or "" for unit in sample.units],
        layout=flat if rows * cols > 1 else [],
        fields=fields,
        sensors=sensors,
    )
