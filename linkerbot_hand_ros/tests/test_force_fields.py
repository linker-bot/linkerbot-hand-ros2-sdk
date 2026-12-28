"""One numerical tactile path with ordered low-rate sensor layouts."""

from dataclasses import replace
from math import isnan
from struct import pack

import pytest
from linkerbot_hand import TactileMatrix, TelemetrySemantic
from linkerbot_hand.api._force import merge_force_samples
from linkerbot_hand.api._projections import project_force
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.conversion import (
    device_description_to_message,
    force_field_to_message,
)
from linkerbot_hand_ros.state_publisher import SnapshotPublisher
from sample_data import Node, build_force, meta, sensor_sample, snapshot
from test_state_publisher import publish


def o30_tashan_sample(metadata=None, *, side="left", missing=()):
    caps = get_declared_capabilities("O30", side=side)
    names = ("thumb", "index", "middle", "ring", "pinky")
    sensors = tuple(
        sensor_sample(
            name,
            index,
            "Fn_F32_1;Ft_F32_1;Fd_U16_1;Px_U32_1" if name not in missing else "",
            pack("<ffHI", index * 1.25, 0.5, 90, 7) if name not in missing else b"",
            sensor_type="TASHAN_GATHER" if name not in missing else "NO_SENSOR",
            rows=0,
            columns=0,
        )
        for index, name in enumerate(names, 1)
    )
    return build_force(caps, sensors=sensors)


@pytest.mark.parametrize("disabled", [False, True])
def test_compact_sdk_fields_preserve_ros_metadata_from_canonical_sources(disabled):
    caps, _ = o30_tashan_sample(missing=("index",))
    caps = replace(
        caps,
        telemetry=tuple(
            replace(
                value,
                raw_unit="test unit",
                raw_encoding="test encoding",
                raw_scale_note="test scale note",
            )
            if value.semantic is TelemetrySemantic.FORCE
            else value
            for value in caps.telemetry
        ),
        firmware_unsupported_telemetry=(TelemetrySemantic.FORCE,) if disabled else (),
    )
    output = device_description_to_message(caps)
    assert (
        "force" not in [stream.semantic for stream in output.streams]
        if disabled
        else output.tactile_state == "available"
    )
    assert len(output.sensors) == 5 and not output.sensors[1].fields
    for sensor in output.sensors:
        for field in sensor.fields:
            assert field.semantic in {"fn", "ft", "fd", "px"}
            assert field.element_count == 1
            assert field.rows == field.columns == 0
    assert not hasattr(output, "force_fields")


@pytest.mark.parametrize("model", ["L6", "O6", "L20Lite", "L30"])
def test_matrix_models_publish_fn_with_physical_dimensions(model):
    caps = get_declared_capabilities(
        model, **({} if model == "L30" else {"side": "right"})
    )
    force = caps.telemetry_channel(TelemetrySemantic.FORCE)
    count, rows, columns = force.shape
    tactile = tuple(
        TactileMatrix(
            name,
            rows,
            columns,
            tuple(tuple(0 for _ in range(columns)) for _ in range(rows)),
        )
        for name in force.channels
    )
    caps, sample = build_force(caps, tactile=tactile)
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    publish(publisher, snapshot(caps, force=sample), capabilities=caps)
    field = node.publishers["~/state/force_fn"].messages[-1]
    assert len(field.sensors) == count and len(field.sensors[0].raw) == rows * columns
    assert list(field.units) == [force.raw_unit or ""] * count
    assert list(field.sensors[0].get_fields_and_field_types()) == ["raw"]
    assert (field.rows, field.cols, list(field.fields)) == (rows, columns, ["fn"])
    sensors = device_description_to_message(caps).sensors
    assert [
        (s.sensor_name, s.fields[0].rows, s.fields[0].columns) for s in sensors
    ] == [(name, rows, columns) for name in force.channels]
    assert set(field.get_fields_and_field_types()) == {
        "header",
        "rows",
        "cols",
        "units",
        "layout",
        "fields",
        "sensors",
    }


def test_independent_scalar_read_keeps_the_original_matrix_timestamp():
    caps = get_declared_capabilities("L20Lite", side="right")
    force = caps.telemetry_channel(TelemetrySemantic.FORCE)
    _, rows, columns = force.shape
    tactile = tuple(
        TactileMatrix(name, rows, columns, tuple((0,) * columns for _ in range(rows)))
        for name in force.channels
    )
    caps, fn = build_force(caps, tactile=tactile, sequence=1)
    _, fns = build_force(
        caps, raw=(1, 2, 3, 4, 5), semantic=TelemetrySemantic.FORCE_FNS, sequence=2
    )
    aggregate = project_force(merge_force_samples(fn._source, fns._source))
    node = Node()
    p = SnapshotPublisher(node, caps).create()
    publish(p, snapshot(caps, force=fn), capabilities=caps)
    old = node.publishers["~/state/force_fn"].messages[-1].header
    publish(p, snapshot(caps, force=aggregate))
    assert len(node.publishers["~/state/force_fn"].messages) == 1
    assert (
        node.publishers["~/state/force_fns"].messages[-1].header.stamp.nanosec
        == fns.fns.meta.collected_at.nanosec
    )
    assert len(node.publishers["~/state/force_fn"].messages) == 1
    assert node.publishers["~/state/force_fn"].messages[-1].header == old


@pytest.mark.parametrize("side", ["left", "right"])
def test_tashan_resultants_stay_scalars_without_invented_taxels(side):
    caps, sample = o30_tashan_sample(side=side)
    message = device_description_to_message(caps)
    for name in ("fn", "ft", "fd", "px"):
        field = sample.field(name)
        output = force_field_to_message(field)
        layouts = [
            next(f for f in sensor.fields if f.semantic == name)
            for sensor in message.sensors
        ]
        assert len(output.sensors) == 5 and all(len(s.raw) == 1 for s in output.sensors)
        assert all(s.rows == s.columns == 0 and s.element_count == 1 for s in layouts)
        assert all(s.unit == ("g" if name in {"fn", "ft"} else "") for s in layouts)


@pytest.mark.parametrize("missing", ["thumb", "index", "pinky"])
def test_absent_descriptor_sensor_retains_its_ordered_slot(missing):
    caps, sample = o30_tashan_sample(missing=(missing,))
    field = force_field_to_message(sample.fn)
    layouts = device_description_to_message(caps).sensors
    assert len(field.sensors) == len(layouts) == 5
    index = [s.sensor_name for s in layouts].index(missing)
    assert not field.sensors[index].raw and not layouts[index].fields
    assert all(s.raw for i, s in enumerate(field.sensors) if i != index)


def test_duplicate_descriptor_semantics_keep_all_segments_in_order():
    caps = get_declared_capabilities("O30", side="right")
    sensor = sensor_sample(
        "thumb", 1, "Fn_U8_2;Ft_U8_1;Fn_U8_2", bytes([1, 2, 9, 3, 4]), rows=1, columns=4
    )
    caps, sample = build_force(caps, sensors=(sensor,))
    fields = device_description_to_message(caps).sensors[0].fields
    assert [f.semantic for f in fields] == ["fn", "ft"]
    assert [f.element_count for f in fields] == [4, 1]
    assert list(force_field_to_message(sample.fn).sensors[0].raw) == [
        1.0,
        2.0,
        3.0,
        4.0,
    ]


def test_partial_validity_and_unknown_online_are_not_replaced_by_zero():
    from linkerbot_hand import ForceFieldSample

    sample = ForceFieldSample(
        "fds", ((12, 255), None, (0,)), meta(), ((True, False), None, (True,))
    )
    message = force_field_to_message(sample)
    assert message.sensors[0].raw[0] == 12.0
    assert isnan(message.sensors[0].raw[1])
    assert not message.sensors[1].raw and list(message.sensors[2].raw) == [0.0]
    assert message.cols == 0
    assert all(
        "online" not in sensor.get_fields_and_field_types()
        for sensor in message.sensors
    )


def test_l20_publishes_six_by_twelve_with_row_major_values():
    caps = get_declared_capabilities("L20", side="left")
    sensor = sensor_sample("thumb", 1, "Fn_U8_72", bytes(range(72)), rows=12, columns=6)
    caps, sample = build_force(caps, sensors=(sensor,))
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    publish(publisher, snapshot(caps, force=sample), capabilities=caps)
    field = node.publishers["~/state/force_fn"].messages[-1]
    assert (field.rows, field.cols) == (6, 12)
    assert list(field.layout) == [1] * 72
    assert list(field.sensors[0].raw) == [
        float(r * 6 + c) for c in range(6) for r in range(12)
    ]


@pytest.mark.parametrize("shape", [(2, 2), (0, 0), (1, 1)])
def test_generic_xyz_field_is_published_without_yuanchu_layout_requirement(shape):
    rows, columns = shape
    count = rows * columns or 4
    sensor = sensor_sample(
        "thumb",
        1,
        f"xyz_I16_{count}",
        pack("<" + "h" * (count * 3), *range(count * 3)),
        rows=rows,
        columns=columns,
    )
    caps, sample = build_force(
        get_declared_capabilities("O30", side="right"), sensors=(sensor,)
    )
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    publish(publisher, snapshot(caps, force=sample), capabilities=caps)
    output = node.publishers["~/state/force_xyz"].messages[-1]
    assert list(output.fields) == ["x", "y", "z"]
    assert list(output.sensors[0].raw) == [
        float(i * 3 + axis) for axis in range(3) for i in range(count)
    ]
    if rows and columns:
        assert (output.rows, output.cols) == (3, count)
        assert list(output.layout) == [1] * count
    else:
        assert (output.rows, output.cols) == (0, 0) and not output.layout


def test_heterogeneous_xyz_layouts_keep_values_without_inventing_common_shape():
    sensors = tuple(
        sensor_sample(
            name,
            index,
            f"xyz_I16_{rows * cols}",
            bytes(rows * cols * 6),
            rows=rows,
            columns=cols,
        )
        for name, index, rows, cols in (("thumb", 1, 2, 2), ("index", 2, 3, 2))
    )
    caps, sample = build_force(
        get_declared_capabilities("O30", side="right"), sensors=sensors
    )
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    publish(publisher, snapshot(caps, force=sample), capabilities=caps)
    output = node.publishers["~/state/force_xyz"].messages[-1]
    assert [len(s.raw) for s in output.sensors] == [12, 18]
    assert output.rows == output.cols == 0 and not output.layout


def test_high_rate_units_preserve_mixed_and_missing_sensor_slots():
    from linkerbot_hand import ForceFieldSample

    sample = ForceFieldSample("fn", ((0,), None, (1,)), meta(), units=("N", None, "mN"))
    message = force_field_to_message(sample)
    assert list(message.units) == ["N", "", "mN"]
    assert [list(sensor.raw) for sensor in message.sensors] == [[0.0], [], [1.0]]


def test_hop_o6_full_pad_geometry_agrees_in_sdk_description_and_state():
    from linkerbot_hand.api.sensor_info import sensor_info_from_profile

    caps = get_declared_capabilities("O6", side="right", protocol="hop")
    sensor = sensor_sample(
        "thumb",
        1,
        "Fn_U8_72",
        bytes(range(72)),
        sensor_type="TSSP_HWK",
        rows=12,
        columns=6,
        fill=False,
    )
    caps, sample = build_force(caps, sensors=(sensor,))
    layout = sensor_info_from_profile(caps)["thumb"].layout
    assert layout == ((1,) * 6,) * 12
    description = device_description_to_message(caps).sensors[0]
    field = description.fields[0]
    assert (description.rows, description.columns, field.rows, field.columns) == (
        12,
        6,
        12,
        6,
    )
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    try:
        publish(publisher, snapshot(caps, force=sample), capabilities=caps)
        output = node.publishers["~/state/force_fn"].messages[-1]
        assert (output.rows, output.cols) == (12, 6)
        assert list(output.layout) == [1] * 72
        assert list(output.sensors[0].raw) == list(range(72))
    finally:
        publisher.destroy()


def test_independent_axes_discover_and_publish_without_merging_or_remapping():
    caps = get_declared_capabilities("O30", side="right")
    sensor = sensor_sample(
        "thumb",
        1,
        "x_I16_19;y_I16_19;z_I16_19",
        pack("<57h", *range(-28, 29)),
        sensor_type="TSSP_YC",
        rows=5,
        columns=7,
        fill=False,
    )
    caps, sample = build_force(caps, sensors=(sensor,))
    description = device_description_to_message(caps).sensors[0]
    assert [field.semantic for field in description.fields] == ["x", "y", "z"]
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    try:
        publish(publisher, snapshot(caps, force=sample), capabilities=caps)
        assert "~/state/force_xyz" not in node.publishers
        for name, start in zip(("x", "y", "z"), (-28, -9, 10), strict=True):
            message = node.publishers[f"~/state/force_{name}"].messages[-1]
            assert list(message.fields) == [name]
            assert (message.rows, message.cols) == (5, 7)
            assert sum(message.layout) == 19
            assert list(message.sensors[0].raw) == list(range(start, start + 19))
            assert list(message.units) == ["g"]
    finally:
        publisher.destroy()
