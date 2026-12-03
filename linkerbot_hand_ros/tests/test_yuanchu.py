"""YuanChu ROS serialization, shared polling and publication regressions."""

from dataclasses import replace
from struct import pack

import pytest
from linkerbot_hand import PollingPlan, TelemetrySemantic, UnsupportedOperationError
from linkerbot_hand.capabilities.polling import resolve_poll_rates
from linkerbot_hand.protocols.base import SamplePayload
from linkerbot_hand.protocols.hop.sensors import (
    decode_tactile_fields,
    parse_tactile_descriptor,
)
from linkerbot_hand.runtime._force_samples import build_force_sample
from linkerbot_hand_ros.conversion import force_field_to_message
from linkerbot_hand_ros.driver_config import read_driver_configuration
from linkerbot_hand_ros.parameter_updates import PARAMETER_DEFAULTS
from linkerbot_hand_ros.state_publisher import SnapshotPublisher
from rclpy.serialization import deserialize_message, serialize_message
from test_force_fields import Node, meta, o30_tashan_sample, publish, snapshot
from test_state_publisher import _o30_force_sample

from linkerbot_hand_msgs.msg import HandForceField, HandTactileSensorState


def yc_sample():
    caps, _ = o30_tashan_sample(meta())
    descriptor = "xyz_I32_19;xS_I32_1;yS_I32_1;zS_I32_1;T_I8_1"
    descriptors = parse_tactile_descriptor(descriptor, total_data_length=241)
    # Distinct points/components expose wrong flatten order and sign conversion.
    values = tuple(v for i in range(19) for v in (i, -i - 1, i * 100))
    raw = pack("<60ib", *values, -123, 456, -789, -5)
    sensors = tuple(
        replace(
            sensor,
            metadata=replace(
                sensor.metadata,
                sensor_type="TSSP_YC",
                data_unit="0.01N",
                maximum_rows=5,
                maximum_columns=7,
                requested_rows=5,
                requested_columns=7,
                descriptor_text=descriptor,
                field_descriptors=descriptors,
                total_data_length=241,
            ),
            raw_data=raw,
            fields=decode_tactile_fields(descriptors, raw),
        )
        for sensor in _o30_force_sample(meta()).sensors
    )
    caps = replace(caps, tactile_sensors=tuple(sensor.metadata for sensor in sensors))
    force = build_force_sample(
        SamplePayload(semantic=TelemetrySemantic.FORCE, sensors=sensors), meta(), caps
    )
    return caps, force, values


def test_yc_publication_round_trip_and_no_fabricated_fn():
    caps, force, values = yc_sample()
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    publish(publisher, snapshot(caps, force))
    for name in ("xyz", "xs", "ys", "zs", "t"):
        message = node.publishers[f"~/state/force_{name}"].messages[-1]
        assert (
            deserialize_message(serialize_message(message), HandForceField) == message
        )
        assert len(message.sensors) == 5
    xyz = node.publishers["~/state/force_xyz"].messages[-1]
    for sensor in xyz.sensors:
        assert sensor.element_count == 19 and sensor.component_count == 3
        assert list(sensor.raw) == list(values)
        assert list(sensor.valid_values) == [True] * 19
        assert sensor.unit == "0.01N"
    assert node.publishers["~/state/force_t"].messages[-1].sensors[0].unit == "degC"
    assert list(node.publishers["~/state/force_xs"].messages[-1].sensors[0].raw) == [
        -123
    ]
    assert (
        not node.publishers.get("~/state/force_fn")
        or not node.publishers["~/state/force_fn"].messages
    )
    native = node.publishers["~/state/tactile_sensors"].messages[-1]
    native = deserialize_message(serialize_message(native), HandTactileSensorState)
    assert native.sensors[0].fields[0].component_count == 3
    assert list(native.sensors[0].fields[0].values) == list(values)
    assert publish(publisher, snapshot(caps, force)) == 0


def test_xyz_missing_and_invalid_points_keep_structure():
    _, force, _ = yc_sample()
    field = replace(
        force.xyz,
        raw=(force.xyz.raw[0], None),
        sensor_names=("thumb", "index"),
        units=("0.01N", None),
        encodings=("I32", None),
        valid_values=((False,) + (True,) * 18, None),
    )
    message = force_field_to_message(field, ros_now_ns=1)
    assert message.sensors[0].valid_values[0] == False
    assert len(message.sensors[0].raw) == 57
    assert not message.sensors[1].present and not message.sensors[1].raw
    assert (
        message.sensors[1].element_count == 0
        and message.sensors[1].component_count == 3
    )


def test_yc_rates_parameters_runtime_update_and_capability_validation():
    params = dict(
        PARAMETER_DEFAULTS,
        model="O30",
        angles_hz=0.0,
        force_xyz_hz=10.0,
        force_xs_hz=10.0,
        force_ys_hz=10.0,
        force_zs_hz=10.0,
        force_t_hz=1.0,
    )
    config = read_driver_configuration(params.__getitem__)
    caps, _, _ = yc_sample()
    assert resolve_poll_rates(config.polling_plan, caps) == {
        TelemetrySemantic.FORCE: 10
    }
    updated = config.with_runtime_rates({"force_xyz_hz": 20.0})
    assert updated.polling_plan.force_xyz_hz == 20
    assert resolve_poll_rates(updated.polling_plan, caps) == {
        TelemetrySemantic.FORCE: 20
    }
    tashan, _ = o30_tashan_sample(meta())
    with pytest.raises(UnsupportedOperationError):
        resolve_poll_rates(PollingPlan(force_xyz_hz=10), tashan)


def test_legacy_scalar_and_array_dimensions():
    caps, tashan = o30_tashan_sample(meta())
    for field in tashan.fields:
        message = force_field_to_message(field, ros_now_ns=1)
        assert all(s.element_count == s.component_count == 1 for s in message.sensors)
    native = _o30_force_sample(meta())
    jzg = build_force_sample(
        SamplePayload(semantic=TelemetrySemantic.FORCE, sensors=native.sensors),
        meta(),
        caps,
    )
    for field in jzg.fields:
        message = force_field_to_message(field, ros_now_ns=1)
        assert all(s.component_count == 1 for s in message.sensors)
        assert all(
            s.element_count == (70 if field.name == "fn" else 1)
            for s in message.sensors
        )


@pytest.mark.parametrize("variant", ["yuanchu", "tashan"])
def test_automatic_force_rate_publishes_every_available_field(variant):
    caps, force = yc_sample()[:2] if variant == "yuanchu" else o30_tashan_sample(meta())
    params = dict(PARAMETER_DEFAULTS, model="O30", angles_hz=0.0, force_hz=20.0)
    config = read_driver_configuration(params.__getitem__)
    assert resolve_poll_rates(config.polling_plan, caps) == {
        TelemetrySemantic.FORCE: 20
    }
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    publish(publisher, snapshot(caps, force))
    for field in force.fields:
        assert len(node.publishers[f"~/state/force_{field.name}"].messages) == 1
    stopped = config.with_runtime_rates({"force_hz": 0.0})
    assert resolve_poll_rates(stopped.polling_plan, caps) == {}
