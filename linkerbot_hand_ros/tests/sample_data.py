"""Fixtures built through the SDK's real cache-to-public projection boundary."""

from dataclasses import fields, replace
from types import SimpleNamespace

from linkerbot_hand import (
    HandDevice,
    SampleMeta,
    SampleTimestamp,
    TactileSensorMetadata,
    TactileSensorSample,
    TelemetrySemantic,
)
from linkerbot_hand.api._projections import project_force, project_snapshot
from linkerbot_hand.api._readings import SampleMeta as NativeMeta
from linkerbot_hand.api.enums import DataOrigin
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand.protocols.base import SamplePayload
from linkerbot_hand.protocols.hop.sensors import (
    decode_tactile_fields,
    parse_tactile_descriptor,
)
from linkerbot_hand.runtime._force_samples import ForceSampleBuilder


def meta(sequence=1):
    return SampleMeta(sequence, SampleTimestamp(sequence, 123))


def native_meta(sequence=1):
    return NativeMeta(
        sequence, sequence * 1_000_000_000 + 123, 1, DataOrigin.DEVICE_RESPONSE
    )


def sensor_sample(
    name, index, descriptor, raw, sensor_type="TSSP_JZG", rows=10, columns=7, fill=True
):
    descriptors = (
        parse_tactile_descriptor(descriptor, total_data_length=len(raw))
        if descriptor
        else ()
    )
    metadata = TactileSensorMetadata(
        selected_sensor=index,
        sensor_name=name,
        sensor_type=sensor_type,
        data_unit="g",
        data_range=255,
        maximum_rows=rows,
        maximum_columns=columns,
        requested_rows=rows,
        requested_columns=columns,
        valid_data_position_mode=False,
        rectangle_fill=fill,
        descriptor_text=descriptor or None,
        field_descriptors=descriptors,
        total_data_length=len(raw),
    )
    # SDK 1.x retains the original wire bytes; 2.x keeps only decoded fields.
    wire = (
        {"raw_data": raw}
        if any(field.name == "raw_data" for field in fields(TactileSensorSample))
        else {}
    )
    return TactileSensorSample(
        metadata=metadata,
        fields=decode_tactile_fields(descriptors, raw) if descriptors else (),
        **wire,
    )


def build_force(
    caps,
    *,
    sensors=(),
    tactile=(),
    raw=(),
    semantic=TelemetrySemantic.FORCE,
    sequence=1,
):
    if sensors:
        caps = replace(
            caps, tactile_sensors=tuple(sensor.metadata for sensor in sensors)
        )
    native = ForceSampleBuilder().build(
        SamplePayload(semantic=semantic, sensors=sensors, tactile=tactile, raw=raw),
        native_meta(sequence),
        caps,
    )
    return caps, project_force(native)


def o30_sensors(missing=()):
    return tuple(
        sensor_sample(
            name,
            index,
            "FnS_U16_1;Fn_U8_70" if name not in missing else "",
            (index * 3).to_bytes(2, "little") + bytes(range(70))
            if name not in missing
            else b"",
            sensor_type="NO_SENSOR" if name in missing else "TSSP_JZG",
        )
        for index, name in enumerate(("thumb", "index", "middle", "ring", "pinky"), 1)
    )


def o30_force(sequence=1, missing=()):
    caps = get_declared_capabilities("O30", side="left")
    return build_force(caps, sensors=o30_sensors(missing), sequence=sequence)


def snapshot(caps, **values):
    native = HandDevice(
        model=caps.model,
        side=None if caps.model == "L30" else caps.side,
        transport=object(),
    )._initial_snapshot
    native_values = {
        name: getattr(value, "_source", value) for name, value in values.items()
    }
    return project_snapshot(
        replace(native, connection_generation=1, **native_values), caps
    )


class Recorder:
    def __init__(self):
        self.messages = []
        self.subscribers = 1
        self.is_activated = True

    def publish(self, message):
        import copy

        self.messages.append(copy.deepcopy(message))

    def on_activate(self, state):
        self.is_activated = True

    def get_subscription_count(self):
        return self.subscribers


class Node:
    def __init__(self, joint_states=False):
        self.publishers = {}
        self.destroyed = []
        self.joint_states = joint_states

    def get_parameter(self, name):
        return SimpleNamespace(value=self.joint_states)

    def create_publisher(self, kind, topic, *args, **kwargs):
        self.publishers[topic] = Recorder()
        return self.publishers[topic]

    create_lifecycle_publisher = create_publisher

    def destroy_publisher(self, publisher):
        self.destroyed.append(publisher)

    destroy_lifecycle_publisher = destroy_publisher
