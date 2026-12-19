"""Private driver/client metadata, projected from the SDK runtime profile."""

from __future__ import annotations

from linkerbot_hand import CommandSemantic, ValidationError
from linkerbot_hand.api.sensor_info import sensor_info_from_profile
from linkerbot_hand.capabilities.types import DeviceCapabilities

from linkerbot_hand_msgs import msg as ros_messages


def device_description_to_message(
    profile: DeviceCapabilities, *, connection_generation: int = 0
) -> ros_messages.HandDeviceDescription:
    if not isinstance(profile, DeviceCapabilities):
        raise ValidationError("profile must be DeviceCapabilities")
    angle = profile.command(CommandSemantic.ANGLES)
    information = sensor_info_from_profile(profile)
    units = {
        name: dict(zip(info.fields, info.units, strict=True))
        for name, info in information.items()
    }
    sensors = {}
    for field in profile.force_fields:
        for layout in _force_layout(profile, field, units, information):
            name = layout.pop("sensor_name")
            sensor = sensors.get(name)
            if sensor is None:
                native = next(
                    (
                        item
                        for item in profile.tactile_sensors
                        if item.sensor_name == name
                    ),
                    None,
                )
                info = information.get(name)
                occupancy = info.layout if info else None
                sensor = ros_messages.TactileSensorLayout(
                    sensor_name=name,
                    sensor_type=(info.sensor_type or "") if info else "",
                    rows=len(occupancy) if occupancy else 0,
                    columns=len(occupancy[0]) if occupancy else 0,
                    layout=[value for row in occupancy for value in row]
                    if occupancy
                    else [],
                    data_unit=(native.data_unit or "") if native else "",
                    data_range=native.data_range if native else 0,
                )
                sensors[name] = sensor
            if layout["element_count"]:
                sensor.fields.append(
                    ros_messages.TactileFieldLayout(semantic=field.name, **layout)
                )
    # Preserve absent/unknown sensor slots even if no quantity is readable.
    for name, info in information.items():
        if name not in sensors:
            sensors[name] = ros_messages.TactileSensorLayout(
                sensor_name=name,
                sensor_type=info.sensor_type or "",
                rows=len(info.layout) if info.layout else 0,
                columns=len(info.layout[0]) if info.layout else 0,
                layout=[v for row in info.layout for v in row] if info.layout else [],
            )
    return ros_messages.HandDeviceDescription(
        connection_generation=connection_generation,
        verified=profile.identity.verified,
        model=profile.model,
        side=profile.side.value,
        protocol=profile.protocol.value,
        transport=profile.transport.kind.value,
        angle_command_feedback=bool(angle and angle.returns_current_state),
        enable=profile.operations.enable,
        disable=profile.operations.disable,
        joints=[
            ros_messages.JointControl(
                name=joint.name,
                raw_range=_range(joint.raw_angle_range),
                percent=ros_messages.PercentMapping(
                    supported=joint.percent_mapping is not None,
                    raw_at_zero=float(joint.percent_mapping.raw_at_zero)
                    if joint.percent_mapping
                    else 0.0,
                    raw_at_hundred=float(joint.percent_mapping.raw_at_hundred)
                    if joint.percent_mapping
                    else 0.0,
                ),
            )
            for joint in profile.joints
        ]
        if angle
        else [],
        commands=[
            ros_messages.RawCommandSpec(
                semantic=cmd.semantic.value,
                raw_ranges=[_range(cmd.range_for(i)) for i in range(len(cmd.channels))],
            )
            for cmd in profile.commands
            if cmd.semantic is not CommandSemantic.ANGLES
        ],
        streams=[
            ros_messages.StreamPolicy(
                semantic=stream.semantic.value,
                channel_names=list(stream.channels),
                stale_after_s=float(stream.stale_after_s),
            )
            for stream in profile.telemetry
            if stream.semantic not in profile.firmware_unsupported_telemetry
        ],
        tactile_state=(
            "undiscovered"
            if any(f.supported is None for f in profile.force_fields)
            else "available"
            if any(f.supported is True for f in profile.force_fields)
            else "absent"
            if information
            and all(s.sensor_type == "NO_SENSOR" for s in information.values())
            else "unsupported"
        ),
        sensors=list(sensors.values()),
    )


def _range(value):
    return ros_messages.NumericRange(
        minimum=float(value.minimum),
        maximum=float(value.maximum),
        integer_only=value.integer_only,
        has_step=value.step is not None,
        step=float(value.step) if value.step is not None else 0.0,
    )


def _force_layout(capabilities, field, units, information):
    """Keep all sensor slots; native duplicate descriptor segments retain order."""
    telemetry = (
        capabilities.telemetry_channel(field.query_channel)
        if field.query_channel
        else None
    )
    if telemetry is None:
        return []
    if telemetry.payload_projection.value == "tactile_descriptor":
        result = []
        for sensor in capabilities.tactile_sensors:
            segments = [
                item
                for item in sensor.field_descriptors
                if item.semantic.lower() == field.name
            ]
            count = sum(item.element_count for item in segments)
            info = information.get(sensor.sensor_name)
            occupancy = info.layout if info else None
            rows, columns = (len(occupancy), len(occupancy[0])) if occupancy else (0, 0)
            shaped = (
                field.name != "xyz"
                and count == rows * columns
                and bool(occupancy)
                and all(value == 1 for row in occupancy for value in row)
            )
            result.append(
                {
                    "sensor_name": sensor.sensor_name,
                    "unit": units.get(sensor.sensor_name, {}).get(field.name) or "",
                    "encoding": ";".join(item.data_type for item in segments),
                    "element_count": count,
                    "component_count": 3 if field.name == "xyz" else 1,
                    "rows": rows if shaped else 0,
                    "columns": columns if shaped else 0,
                }
            )
        return result
    matrix = len(telemetry.shape) == 3
    rows, columns = telemetry.shape[-2:] if matrix else (0, 0)
    if telemetry.max_matrix_cells is not None:
        return [
            {
                "sensor_name": name,
                "unit": telemetry.raw_unit or "",
                "encoding": telemetry.raw_encoding,
                "element_count": rows * columns,
                "component_count": 1,
                "rows": rows,
                "columns": columns,
            }
            for name, (rows, columns) in zip(
                field.sensor_names,
                telemetry.matrix_shapes or ((0, 0),) * len(field.sensor_names),
                strict=True,
            )
        ]
    return [
        {
            "sensor_name": name,
            "unit": units.get(name, {}).get(field.name) or "",
            "encoding": telemetry.raw_encoding,
            "element_count": rows * columns if matrix else 1,
            "component_count": 3 if field.name == "xyz" else 1,
            "rows": rows,
            "columns": columns,
        }
        for name in telemetry.channels
    ]
