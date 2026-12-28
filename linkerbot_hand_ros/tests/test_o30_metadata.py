"""SDK metadata must survive ROSIDL conversion and serialization."""

from dataclasses import replace

import pytest
from linkerbot_hand import (
    DeviceInfo,
    HandSide,
    VersionField,
)
from linkerbot_hand_ros.conversion import (
    device_description_to_message,
    device_info_to_message,
    force_field_to_message,
)
from rclpy.serialization import deserialize_message, serialize_message
from test_message_conversion import _capabilities, _meta


def roundtrip(message):
    return deserialize_message(serialize_message(message), type(message))


@pytest.mark.parametrize("present", [False, True])
def test_extended_identity_presence_values_and_version_bytes_are_preserved(present):
    values = {
        "protocol_name": "HOP",
        "protocol_version": "0.0.4",
        "power_supply_range": "12V~24V",
        "microcontroller_uid": "TEST-UID",
        "build_time": "2026-09-17 10:00:00",
        "supported_interfaces": "CAN、串口",
    }
    versions = {
        "adapter_board_version": "V1.1.0",
        "control_board_version": "V1.2.0",
        "bootloader_version": "V1.3.0",
    }
    if not present:
        values = dict.fromkeys(values)
        versions = dict.fromkeys(versions)
    reported_side = HandSide.LEFT if present else None
    capabilities = _capabilities("O30")
    capabilities = replace(
        capabilities,
        identity=replace(
            capabilities.identity, **values, **versions, reported_side=reported_side
        ),
    )
    description = roundtrip(device_description_to_message(capabilities))
    assert not hasattr(description, "identity")
    assert description.model == "O30"

    info = DeviceInfo(
        model="O30",
        serial_number=None,
        pcb_version=None,
        firmware_version=None,
        mechanical_version=None,
        product_code=None,
        sensor_variant=None,
        side=HandSide.LEFT,
        meta=_meta(),
        **values,
        reported_side=reported_side,
        **{
            field: None if value is None else VersionField(text=value)
            for field, value in versions.items()
        },
    )
    info_msg = roundtrip(device_info_to_message(info))
    for field, expected in values.items():
        assert not hasattr(info_msg, f"has_{field}")
        assert getattr(info_msg, field) == (expected or "")
    for field, expected in versions.items():
        version = getattr(info_msg, field)
        assert version.text == (expected or "")
    assert info_msg.reported_side == ("left" if present else "")


def test_window_metadata_is_low_rate_and_never_reshapes_actual_values():
    from sample_data import build_force, o30_sensors

    caps = _capabilities("O30")
    sensors = list(o30_sensors())
    sensors[0] = replace(
        sensors[0],
        metadata=replace(sensors[0].metadata, requested_rows=5, requested_columns=3),
    )
    caps, sample = build_force(caps, sensors=tuple(sensors))
    layout = roundtrip(device_description_to_message(caps)).sensors[0]
    state = roundtrip(force_field_to_message(sample.fn))
    assert not hasattr(layout, "maximum_rows")
    assert len(state.sensors[0].raw) == 70
    assert not hasattr(state.sensors[0], "raw_bytes")
    field = next(field for field in layout.fields if field.semantic == "fn")
    assert field.rows == field.columns == 0
