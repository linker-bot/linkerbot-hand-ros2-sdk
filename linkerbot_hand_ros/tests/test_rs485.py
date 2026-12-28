"""Real RTU codec, serial ownership, HandDevice and ROS lifecycle integration."""

import json
import struct
import threading
from dataclasses import replace

import pytest
import rclpy
from linkerbot_hand import (
    CommandSemantic,
    CommandStage,
    TelemetrySemantic,
    ValidationError,
)
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand.discovery import (
    discover_hands,
)
from linkerbot_hand.discovery.rs485 import RS485DiscoverySource
from linkerbot_hand_ros.command_router import route_raw_command
from linkerbot_hand_ros.conversion import (
    device_description_to_message,
    force_field_to_message,
)
from linkerbot_hand_ros.discovery_config import (
    discovery_settings,
    parse_discovery_config,
)
from linkerbot_hand_ros.discovery_deployment import (
    deployment_from_selection,
    load_deployment,
    save_deployment,
    select_hands,
)
from linkerbot_hand_ros.driver_config import read_driver_configuration
from linkerbot_hand_ros.node import LinkerbotHandNode
from linkerbot_hand_ros.parameter_updates import PARAMETER_DEFAULTS
from linkerbot_hand_ros.transport_config import (
    ModbusRTUConfiguration,
    parse_transport_configuration,
)
from linkerbot_hand_ros.transport_factory import (
    TransportFactories,
    create_hand_device,
    create_transport,
)
from linkerbot_transport.modbus import ModbusRTUTransport, crc16
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message, serialize_message

from linkerbot_hand_msgs.msg import HandRawCommand
from linkerbot_hand_msgs.srv import GetDeviceInfo, GetRawValues, SetRawValues

CONTROLS = ("angles", "speeds", "current_limits", "torques_limits", "torques")
CONFIGURATION = (
    "configured_angles",
    "configured_torques",
    "configured_speeds",
    "current_limits",
    "temperature_limits",
    "stall_detection_times",
    "stall_thresholds",
    "stall_hold_torques",
)
SETTINGS = (
    "stall_detection_times",
    "stall_thresholds",
    "stall_hold_torques",
    "temperature_limits",
)


class RegisterBus:
    """One port with independently addressed slaves; targets never echo as state."""

    def __init__(self, models):
        self.models = models
        self.l20_matrix_size = 0x23
        self.numbered_matrix = False
        self.inputs = {}
        self.holding = {slave: [0] * 200 for slave in models}
        self.buffer = bytearray()
        self.lock = threading.Lock()
        self.requests = []
        self.closed = False
        for slave, model in models.items():
            words = [0] * 321
            words[: 30 if model == "L20" else 6] = [100] * (30 if model == "L20" else 6)
            if model == "L20":
                uid = b"LHT20-011-253-R-B-1-D".ljust(22, b"\0")
                words[212:223] = [
                    int.from_bytes(uid[i : i + 2], "little") for i in range(0, 22, 2)
                ]
            elif model == "L6":
                words[154:164] = [
                    6,
                    3,
                    1,
                    4,
                    1,
                    ord("L") if slave == 40 else ord("R"),
                    2,
                    4,
                    5,
                    1,
                ]
                words[30:36] = [42] * 6
            else:
                words[30:45] = [
                    6,
                    4,
                    8,
                    3,
                    1,
                    ord("L") if slave == 40 else ord("R"),
                    3,
                    0,
                    0,
                    3,
                    1,
                    3,
                    0,
                    4,
                    1,
                ]
            self.inputs[slave] = words

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.buffer)

    def read(self, size):
        with self.lock:
            data = bytes(self.buffer[:size])
            del self.buffer[:size]
            return data

    def reset_input_buffer(self):
        with self.lock:
            self.buffer.clear()

    def close(self):
        self.closed = True

    def write(self, frame):
        assert crc16(frame[:-2]) == int.from_bytes(frame[-2:], "little")
        slave, fc, address, count = struct.unpack(">BBHH", frame[:6])
        with self.lock:
            self.requests.append((slave, fc, address, count))
            if slave not in self.models:
                return len(frame)
            model = self.models[slave]
            selector, start, size = {
                "L20": (198, 223, self.l20_matrix_size),
                "L6": (36, 56, 0xC6),
                "O6": (18, 45, 0xA4),
            }[model]
            if fc in (3, 4):
                # Unknown identity layouts must be rejected, not all-zero model evidence.
                identity_start = {"L20": 200, "L6": 154, "O6": 30}[model]
                if (
                    fc == 4
                    and address in (200, 154, 30)
                    and address != identity_start
                    and count in (23, 10, 15)
                ):
                    payload = bytes((slave, fc | 0x80, 2))
                else:
                    words = list(
                        (self.inputs if fc == 4 else self.holding)[slave][
                            address : address + count
                        ]
                    )
                    if fc == 4 and start <= address < start + 2 + (
                        (size >> 4) * (size & 15)
                    ):
                        cells = (size >> 4) * (size & 15)
                        matrix = [self.holding[slave][selector], size] + (
                            list(range(cells)) if self.numbered_matrix else [7] * cells
                        )
                        words = (matrix + [0] * 96)[
                            address - start : address - start + count
                        ]
                    payload = bytes((slave, fc, count * 2)) + b"".join(
                        v.to_bytes(2, "big") for v in words
                    )
            elif fc == 6:
                self.holding[slave][address] = count
                payload = frame[:6]
            else:
                assert fc == 16
                self.holding[slave][address : address + count] = struct.unpack(
                    ">" + "H" * count, frame[7:-2]
                )
                payload = frame[:6]
            self.buffer.extend(payload + crc16(payload).to_bytes(2, "little"))
            return len(frame)


def parameters(model, slave=39):
    return {
        **PARAMETER_DEFAULTS,
        "model": model,
        "side": "right",
        "protocol": "modbus_rtu",
        "modbus_slave_id": slave,
        "transport_json": json.dumps(
            {"backend": "modbus_rtu", "port": f"virtual-{model}"}
        ),
        "command_rate_hz": 20.0,
        "angles_hz": 0.0,
        "publish_rate_hz": 0.0,
        "publish_joint_states": True,
    }


@pytest.mark.parametrize("model", ["L20", "L6", "O6"])
def test_configure_has_no_io_and_real_rtu_node_uses_existing_ros_contract(model):
    bus = RegisterBus({39: model})
    opened = []

    def descriptor(config, **kwargs):
        return ModbusRTUTransport(
            config,
            serial_factory=lambda _: opened.append(bus) or bus,
            late_response_guard_s=0.005,
        )

    factories = TransportFactories(modbus_rtu=descriptor)
    rclpy.init()
    node = LinkerbotHandNode(
        namespace=f"rs485_{model.lower()}",
        parameter_overrides=[
            Parameter(k, value=v) for k, v in parameters(model).items()
        ],
        device_factory=lambda config: create_hand_device(
            config, transport_factories=factories
        ),
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert not opened and not bus.requests
        services = {name for name, _ in node.get_service_names_and_types()}
        prefix = node.get_fully_qualified_name()
        profile = node._device._get_profile()
        for name in CONFIGURATION:
            assert (prefix + "/get_" + name in services) == (
                profile.telemetry_channel(TelemetrySemantic(name)) is not None
            )
        assert not set(node._interfaces.snapshot._telemetry_publishers) & {
            TelemetrySemantic(name) for name in CONFIGURATION
        }
        for name in SETTINGS:
            assert (prefix + "/set_" + name in services) == (
                profile.command(CommandSemantic(name)) is not None
            )
        for service in node._interfaces.management._services:
            if service.srv_name.rsplit("/", 1)[-1] in {
                "set_" + name for name in SETTINGS
            }:
                assert service.callback_group is node.default_callback_group
        if model == "L6":
            assert prefix + "/set_stall_hold_currents" not in services
            assert prefix + "/get_stall_protection" not in services
            for name in (
                "set_stall_hold_torques",
                "set_stall_detection_times",
                "set_stall_thresholds",
            ):
                assert prefix + "/" + name in services
        if model == "O6":
            assert prefix + "/get_currents" not in services
            assert prefix + "/set_stall_hold_torques" not in services
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        device = node._device
        assert device.get_health().identity_verified
        response = node._interfaces.management._get_device_info(
            GetDeviceInfo.Request(timeout_s=1.0), GetDeviceInfo.Response()
        )
        assert response.success, response.message
        identity = response.info
        identity = deserialize_message(serialize_message(identity), type(identity))
        assert identity.model == model and identity.reported_side == "right"
        assert identity.serial_number
        assert "hand_version" not in identity.get_fields_and_field_types()
        assert "raw_identity" not in identity.get_fields_and_field_types()
        assert "meta" not in identity.get_fields_and_field_types()
        if model == "L6":
            assert identity.firmware_version.text == "2.4.5"
            assert identity.mechanical_version.text == ""
        elif model == "O6":
            assert identity.firmware_version.text == "3.1.3"
            assert identity.mechanical_version.text == "0.4.1"
        else:
            assert identity.firmware_version.text == ""
        assert {sub.topic_name for sub in node._interfaces.commands._subscriptions} == {
            prefix + "/command/" + name
            for name in CONTROLS
            if profile.command(CommandSemantic(name)) is not None
        }
        angles = device.get_angles(timeout=1)
        joint_state = node._interfaces.snapshot._joint_state(angles)
        joint_state = deserialize_message(
            serialize_message(joint_state), type(joint_state)
        )
        assert tuple(joint_state.position) == angles.raw
        assert (
            not joint_state.name and not joint_state.velocity and not joint_state.effort
        )
        assert device.get_angles(timeout=1, formats=("percent",)).percent
        force = device.get_force("fn", timeout=2)
        assert len(force.fn.raw) == 5
        description = device_description_to_message(device._get_profile())
        assert description.transport == "rs485" and description.protocol == "modbus_rtu"
        shapes = [
            (len(s.layout), len(s.layout[0])) for s in device.get_sensor_info().values()
        ]
        assert [(s.rows, s.columns) for s in description.sensors] == shapes
        node._interfaces.publish_cached_state()
        publisher = node._interfaces.snapshot
        geometry = shapes[0]
        assert publisher._force_shapes["fn"] == geometry
        message = force_field_to_message(
            force.fn, layout=publisher._force_layouts["fn"]
        )
        message = deserialize_message(serialize_message(message), type(message))
        assert (message.rows, message.cols) == geometry
        assert message.fields == ["fn"] and message.units == ["count"] * 5
        assert [tuple(sensor.raw) for sensor in message.sensors] == list(force.fn.raw)
        assert (message.header.stamp.sec, message.header.stamp.nanosec) == (
            force.fn.meta.collected_at.sec,
            force.fn.meta.collected_at.nanosec,
        )
        assert not device._get_profile().operations.write_can_configuration
        assert not device._get_profile().operations.save_parameters
        semantics = (
            [TelemetrySemantic.CONFIGURED_ANGLES, TelemetrySemantic.CONFIGURED_TORQUES]
            if model != "O6"
            else []
        )
        if model == "L20":
            semantics.append(TelemetrySemantic.TEMPERATURE_LIMITS)
        if model == "L6":
            semantics.append(TelemetrySemantic.STALL_HOLD_TORQUES)
            assert device.get_currents(timeout=1).raw == (42,) * 6
        for semantic in semantics:
            response = node._interfaces.management._get_raw_values(
                semantic, GetRawValues.Request(timeout_s=1.0), GetRawValues.Response()
            )
            assert response.success, response.message
            sample = getattr(device.get_snapshot(), semantic.value)
            assert tuple(response.raw) == sample.raw
            assert response.unit == sample.unit == "count"
            assert (response.header.stamp.sec, response.header.stamp.nanosec) == (
                sample.meta.collected_at.sec,
                sample.meta.collected_at.nanosec,
            )
        semantic = (
            CommandSemantic.STALL_HOLD_TORQUES
            if model == "L6"
            else CommandSemantic.TEMPERATURE_LIMITS
            if model == "L20"
            else CommandSemantic.TORQUES
        )
        if model == "O6":
            result = route_raw_command(
                device,
                semantic,
                HandRawCommand(client_id=1, raw=[12.0] * len(device.joint_names)),
            )
            handle = result.handle
        else:
            node._interfaces._status_worker.stop(1.0)
            response = node._interfaces.management._set_raw_values(
                semantic.value,
                SetRawValues.Request(raw=[12.0] * len(device.joint_names)),
                SetRawValues.Response(),
            )
            assert response.accepted, response.message
            tracked = node._interfaces.commands._tracked[response.command_id]
            handle = tracked.handle
        assert handle.wait(1) == CommandStage.ACKNOWLEDGED
        assert device.get_angles(timeout=1).raw == (100,) * len(device.joint_names)
        assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
        assert bus.closed
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("matrix_size", [0x23, 0xC6])
def test_l20_rtu_publisher_preserves_main_matrix_orientation(matrix_size, monkeypatch):
    bus = RegisterBus({39: "L20"})
    bus.l20_matrix_size = matrix_size
    bus.numbered_matrix = True
    factories = TransportFactories(
        modbus_rtu=lambda configuration, **_: ModbusRTUTransport(
            configuration,
            serial_factory=lambda _: bus,
            late_response_guard_s=0.005,
        )
    )
    rclpy.init()
    node = LinkerbotHandNode(
        parameter_overrides=[
            Parameter(name, value=value) for name, value in parameters("L20").items()
        ],
        device_factory=lambda configuration: create_hand_device(
            configuration, transport_factories=factories
        ),
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        force = node._device.get_force("fn", timeout=2)
        rows, columns = matrix_size >> 4, matrix_size & 15
        native = tuple(range(rows * columns))
        assert force.fn.raw == (native,) * 5
        assert {
            (len(sensor.layout), len(sensor.layout[0]))
            for sensor in node._device.get_sensor_info().values()
        } == {(rows, columns)}
        published = []
        publisher = node._interfaces.snapshot._force_field_publishers["fn"]
        monkeypatch.setattr(publisher, "get_subscription_count", lambda: 1)
        monkeypatch.setattr(publisher, "publish", published.append)
        node._interfaces.publish_cached_state()
        assert len(published) == 1
        message = deserialize_message(
            serialize_message(published[0]), type(published[0])
        )
        # Main deliberately displays L20 12x6 matrices transposed as 6x12.
        expected_shape = (6, 12) if matrix_size == 0xC6 else (rows, columns)
        expected = (
            [float(row * 6 + column) for column in range(6) for row in range(12)]
            if matrix_size == 0xC6
            else list(native)
        )
        assert (message.rows, message.cols) == expected_shape
        assert list(message.layout) == [1] * (rows * columns)
        assert [list(sensor.raw) for sensor in message.sensors] == [expected] * 5
        assert list(message.units) == ["count"] * 5
        assert (message.header.stamp.sec, message.header.stamp.nanosec) == (
            force.fn.meta.collected_at.sec,
            force.fn.meta.collected_at.nanosec,
        )
        assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
        assert bus.closed
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize(
    "options",
    [
        {"backend": "modbus_rtu"},
        {"backend": "modbus_rtu", "port": ""},
        {"backend": "modbus_rtu", "port": "x", "slave_id": 39},
        {"backend": "modbus_rtu", "port": "x", "read_timeout_s": 0},
    ],
)
def test_invalid_serial_config_fails_without_io(options):
    with pytest.raises(ValidationError):
        parse_transport_configuration(json.dumps(options))


def test_protocol_backend_mismatch_and_device_baudrate_changes_are_rejected():
    configuration = parse_transport_configuration('{"backend":"modbus_rtu","port":"x"}')
    with pytest.raises(ValidationError):
        create_transport(configuration, get_declared_capabilities("L6", side="right"))
    with pytest.raises(ValidationError):
        create_transport(
            replace(configuration, baudrate=9600),
            get_declared_capabilities("L6", side="right", protocol="modbus_rtu"),
        )
    assert isinstance(configuration, ModbusRTUConfiguration)


@pytest.mark.parametrize(
    "overrides",
    [
        {"modbus_slave_id": 0},
        {"modbus_slave_id": True},
        {"modbus_matrix_rows": 12},
        {"modbus_matrix_rows": 12, "modbus_matrix_columns": 6},
        {"protocol": "legacy", "modbus_slave_id": 39},
    ],
)
def test_driver_rejects_invalid_endpoint_or_matrix(overrides):
    with pytest.raises(ValidationError):
        read_driver_configuration({**parameters("L6"), **overrides}.__getitem__)


def test_serial_discovery_roundtrip_and_two_slaves_share_one_port(
    tmp_path, monkeypatch
):
    config = parse_discovery_config(
        {
            "backends": ["rs485"],
            "rs485": {"ports": ["virtual-bus"], "slave_ids": [39, 40]},
        }
    )
    assert config == parse_discovery_config(discovery_settings(config))
    sessions = []

    def serial(_):
        bus = RegisterBus({39: "L6", 40: "O6"})
        sessions.append(bus)
        return bus

    monkeypatch.setattr(
        "linkerbot_hand.discovery.rs485.ModbusRTUTransport",
        lambda config: ModbusRTUTransport(
            config, serial_factory=serial, late_response_guard_s=0.005
        ),
    )
    source = RS485DiscoverySource()
    config = replace(config, response_timeout_s=0.1)
    report = discover_hands(config, source=source)
    assert len(report.verified_candidates) == 2, report
    selected = select_hands(config, scan=lambda _: report, emit=lambda _: None)
    deployment = deployment_from_selection(config, selected, False)
    path = tmp_path / "deployment.yaml"
    save_deployment(path, deployment)
    loaded = load_deployment(path)
    assert loaded == deployment
    rclpy.init()
    nodes = [
        LinkerbotHandNode(
            namespace=f"bus_{i}",
            discovery_candidate=c,
            parameter_overrides=[Parameter("angles_hz", value=0.0)],
        )
        for i, c in enumerate(report.verified_candidates)
    ]
    try:
        for node in nodes:
            assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
            assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert len(sessions) == 2  # one discovery session, one shared runtime session
        assert nodes[0].trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert nodes[0].trigger_cleanup() == TransitionCallbackReturn.SUCCESS
        assert not sessions[-1].closed
        assert nodes[1]._device.get_angles(timeout=1).raw == (100,) * 6
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
    assert all(bus.closed for bus in sessions)


@pytest.mark.parametrize("name", ["rs485-l20.yaml", "rs485-l6.yaml", "rs485-o6.yaml"])
def test_packaged_manual_examples_validate_without_serial_io(name):
    from pathlib import Path

    from linkerbot_hand_ros.discovery_config import load_yaml

    path = Path(__file__).parents[1] / "config" / name
    values = {
        **PARAMETER_DEFAULTS,
        **load_yaml(path)["linkerbot_hand"]["ros__parameters"],
    }
    config = read_driver_configuration(values.__getitem__)
    device = create_hand_device(config)
    assert not device.get_health().connected
    device.close()
