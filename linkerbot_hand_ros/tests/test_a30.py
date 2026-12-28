"""A30 preview ROS integration without physical hardware."""

import json
from dataclasses import replace

import pytest
import rclpy
from fakes_v1 import DeviceBuilder
from linkerbot_hand import (
    SUPPORTED_MODELS,
    CommandSemantic,
    TelemetrySemantic,
    TransportKind,
    ValidationError,
)
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand.discovery import (
    AmbiguousHandError,
    DiscoveryConfig,
    DiscoveryProblem,
    IncompleteIdentityError,
)
from linkerbot_hand_ros.discovery_deployment import (
    deployment_from_selection,
    load_deployment,
    save_deployment,
    select_hands,
)
from linkerbot_hand_ros.driver_config import read_driver_configuration
from linkerbot_hand_ros.multi_device import (
    MultiHandContainerNode,
    create_discovered_nodes,
    destroy_hand_nodes,
    prepare_discovery_startup,
)
from linkerbot_hand_ros.node import LinkerbotHandNode
from linkerbot_hand_ros.parameter_updates import PARAMETER_DEFAULTS
from linkerbot_hand_ros.transport_config import (
    PythonCANConfiguration,
    SocketCANConfiguration,
)
from linkerbot_hand_ros.transport_factory import (
    TransportFactories,
    create_hand_device,
    create_transport,
)
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from test_discovery_startup import _partial, _report
from test_hop_configuration import hop_candidate
from test_node_v1 import FakePublisher
from test_transport_factory import ConstructorSpy, NoIOTransport

from linkerbot_hand_msgs.srv import ConfigureCAN, SetRawValues

pytestmark = pytest.mark.skipif(
    "A30" not in SUPPORTED_MODELS, reason="A30 SDK required"
)

JOINT_NAMES = (
    "thumb_roll",
    "thumb_yaw",
    "index_yaw",
    "middle_yaw",
    "ring_yaw",
    "pinky_yaw",
    "thumb_cmc",
    "index_mcp",
    "middle_mcp",
    "ring_mcp",
    "pinky_mcp",
    "thumb_mcp",
    "index_pip",
    "middle_pip",
    "ring_pip",
    "pinky_pip",
    "thumb_ip",
    "index_dip",
    "middle_dip",
    "ring_dip",
    "pinky_dip",
)


def parameters(**updates):
    return {
        **PARAMETER_DEFAULTS,
        "model": "a30",
        "side": "right",
        "hop_request_id": 0x123,
        "transport_json": json.dumps(
            {
                "backend": "socketcan",
                "channel": "can0",
                "nominal_bitrate": 1_000_000,
                "data_bitrate": 2_000_000,
            }
        ),
        **updates,
    }


@pytest.mark.parametrize("side", ("left", "right"))
@pytest.mark.parametrize("nominal_bitrate", (500_000, 1_000_000))
@pytest.mark.parametrize(
    "backend,wire",
    (
        ("socketcan", "can"),
        ("socketcan", "can_fd"),
        ("vendor_canfd", "can"),
        ("vendor_canfd", "can_fd"),
        ("python_can", "can"),
    ),
)
def test_a30_manual_configuration_reaches_sdk_and_adapter_without_io(
    side, wire, backend, nominal_bitrate
):
    transport = {"backend": backend, "nominal_bitrate": nominal_bitrate}
    if backend == "socketcan":
        transport["channel"] = "can0"
    elif backend == "python_can":
        transport.update(interface_name="PCAN_USBBUS1", interface_type="pcan")
    if wire == "can_fd":
        transport["data_bitrate"] = 2_000_000
    config = read_driver_configuration(
        parameters(
            side=side, hop_transport=wire, transport_json=json.dumps(transport)
        ).__getitem__
    )
    no_io = NoIOTransport()
    spies = [ConstructorSpy(result=no_io) for _ in range(3)]
    device = create_hand_device(config, transport_factories=TransportFactories(*spies))
    try:
        profile = device._get_profile()
        assert profile.model == "A30"
        assert profile.side.value == side
        assert profile.protocol.value == "hop"
        assert profile.transport.kind.value == wire
        assert tuple(j.name for j in profile.joints) == JOINT_NAMES
        assert config.device_config.hop_request_id == 0x123
        assert not config.device_config.hop_brs
        index = 2 if backend == "vendor_canfd" else 0 if wire == "can" else 1
        assert len(spies[index].calls) == 1
        kwargs = spies[index].calls[0][1]
        if backend == "vendor_canfd":
            assert kwargs["config"].nom_baud == nominal_bitrate
            if wire == "can_fd":
                assert kwargs["config"].dat_baud == 2_000_000
        else:
            assert kwargs["bitrate"] == nominal_bitrate
            if wire == "can_fd":
                assert kwargs["data_bitrate"] == 2_000_000
        assert no_io.io_calls == 0
    finally:
        device.close()


@pytest.mark.parametrize("backend", ("socketcan", "python_can"))
@pytest.mark.parametrize("nominal_bitrate", (500_000, 1_000_000))
def test_a30_classic_real_transport_preserves_nominal_bitrate(backend, nominal_bitrate):
    configuration = (
        SocketCANConfiguration("unused_can", nominal_bitrate=nominal_bitrate)
        if backend == "socketcan"
        else PythonCANConfiguration(
            "PCAN_USBBUS1", "pcan", nominal_bitrate=nominal_bitrate
        )
    )
    capabilities = get_declared_capabilities("A30", side="right", transport_kind="can")
    transport = create_transport(configuration, capabilities)
    try:
        assert transport.pool_key.bitrate == nominal_bitrate
    finally:
        transport.close()


def test_a30_requires_explicit_request_id():
    with pytest.raises(
        ValidationError, match="A30 requires an explicit hop_request_id"
    ):
        read_driver_configuration(parameters(hop_request_id=-1).__getitem__)


@pytest.mark.parametrize("backend", ("socketcan", "vendor_canfd", "python_can"))
def test_a30_requires_explicit_nominal_bitrate_before_constructing_adapter(backend):
    transport = {"backend": backend}
    if backend == "socketcan":
        transport["channel"] = "can0"
    elif backend == "python_can":
        transport.update(interface_name="PCAN_USBBUS1", interface_type="pcan")
    config = read_driver_configuration(
        parameters(
            hop_transport="can", transport_json=json.dumps(transport)
        ).__getitem__
    )
    spies = [ConstructorSpy() for _ in range(3)]
    with pytest.raises(ValidationError, match="requires explicit nominal_bitrate"):
        create_hand_device(config, transport_factories=TransportFactories(*spies))
    assert not any(spy.calls for spy in spies)


@pytest.mark.parametrize("wire", (TransportKind.CAN, TransportKind.CAN_FD))
def test_a30_discovered_configuration_keeps_verified_endpoint(wire):
    candidate = hop_candidate("A30", wire)
    rclpy.init()
    node = LinkerbotHandNode(discovery_candidate=candidate)
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        config = node._configuration
        assert config.model == "A30"
        assert config.device_config.hop_request_id == 0x123
        assert config.device_config.hop_transport is wire
        assert tuple(j.name for j in node._device._get_profile().joints) == JOINT_NAMES
        assert not node._device.get_health().connected
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def missing_side():
    return replace(
        _partial(hop_candidate("A30", TransportKind.CAN_FD, brs=True)),
        reported_side=None,
    )


def test_a30_explicit_side_preserves_candidate_and_deployment(
    missing_side, monkeypatch, tmp_path
):
    candidate = missing_side
    monkeypatch.setattr(
        "linkerbot_hand_ros.discovery_deployment.discover_hands",
        lambda _: _report(candidate),
    )
    rclpy.init()
    container = MultiHandContainerNode(
        parameter_overrides=[
            Parameter("discovery_mode", value="single"),
            Parameter("discovery_side", value="right"),
        ]
    )
    nodes = ()
    try:
        config, selected = prepare_discovery_startup(container)
        assert selected[0].candidate is candidate
        assert selected[0].binding.match["side"] == "right"
        assert "reported_side" not in selected[0].binding.match
        path = tmp_path / "a30.yaml"
        deployment = deployment_from_selection(DiscoveryConfig(), selected, False)
        save_deployment(path, deployment)
        loaded = load_deployment(path)
        selected = select_hands(loaded.discovery, deployment=loaded)
        nodes = create_discovered_nodes(config, selected)
        node = nodes[0]
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        device = node._require_device()
        assert device._get_profile().side.value == "right"
        assert device._config.hop_request_id == 0x123
        assert device._config.hop_brs is True
        assert (
            device._runtime_factory.keywords["expected_fingerprint"]
            == candidate.identity.fingerprint
        )
        assert not device._transport.sent
        changed = replace(
            candidate, identity=replace(candidate.identity, serial_number="other")
        )
        with pytest.raises(ValidationError, match="matched 0"):
            select_hands(
                loaded.discovery, deployment=loaded, scan=lambda _: _report(changed)
            )
    finally:
        destroy_hand_nodes(nodes)
        container.destroy_node()
        rclpy.try_shutdown()


def test_a30_explicit_side_does_not_override_ambiguity_or_other_problems(missing_side):
    def single(*candidates, side=None):
        return select_hands(
            DiscoveryConfig(),
            single_namespace="",
            single_side=side,
            scan=lambda _: _report(*candidates),
        )

    with pytest.raises(IncompleteIdentityError):
        single(missing_side)
    with pytest.raises(AmbiguousHandError):
        single(missing_side, hop_candidate("A30", TransportKind.CAN), side="right")
    with pytest.raises(IncompleteIdentityError):
        single(
            replace(
                missing_side,
                problems=missing_side.problems
                + (DiscoveryProblem("conflict", "ambiguous product"),),
            ),
            side="right",
        )
    with pytest.raises(ValidationError):
        single(hop_candidate("A30", TransportKind.CAN), side="left")
    with pytest.raises(ValidationError):
        single(hop_candidate("O6", TransportKind.CAN), side="left")
    with pytest.raises(ValidationError, match="no verified hands"):
        select_hands(DiscoveryConfig(), scan=lambda _: _report(missing_side))


@pytest.mark.parametrize("side", [None, "left", "right"])
def test_a30_manual_side_source_is_visible_even_with_default(side, monkeypatch):
    rclpy.init()
    values = parameters(angles_hz=0.0, side=side)
    node = LinkerbotHandNode(
        device_factory=DeviceBuilder(),
        parameter_overrides=[
            Parameter(k, value=v) for k, v in values.items() if v is not None
        ],
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert node.get_parameter("side").value == (side or "left")
        output = FakePublisher()
        with monkeypatch.context() as patch:
            patch.setattr(node._interfaces, "diagnostic_publisher", output)
            node._interfaces.publish_diagnostics()
        entries = {kv.key: kv.value for kv in output.messages[-1].status[0].values}
        assert entries["side_source"] == ("explicit" if side else "default_unverified")
        assert entries["configured_side"] == (side or "left")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def a30_node():
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(
        device_factory=builder,
        parameter_overrides=[
            Parameter(name, value=value)
            for name, value in parameters(angles_hz=0.0).items()
        ],
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        yield node, builder.latest_runtime
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_a30_reuses_state_and_low_frequency_management_endpoints(a30_node):
    node, runtime = a30_node
    root = "/linkerbot_hand"
    services = {
        node.resolve_service_name(service.srv_name) for service in node.services
    }
    states = {publisher.topic_name for publisher in node.publishers}
    commands = {subscription.topic_name for subscription in node.subscriptions}
    assert {
        f"{root}/command/{name}"
        for name in (
            "angles",
            "speeds",
            "current_limits",
            "torques_limits",
        )
    } <= commands
    assert {
        f"{root}/state/{name}"
        for name in (
            "angles",
            "measured_speeds",
            "currents",
            "torques",
            "voltages",
            "temperatures",
        )
    } <= states
    assert {
        f"{root}/{name}"
        for name in (
            "get_device_info",
            "can_configuration",
            "get_configured_angles",
            "get_sensor_info",
            "get_stall_protection",
            "recover",
            "get_configured_speeds",
            "get_configured_accelerations",
            "get_current_limits",
            "get_torques_limits",
            "get_motion_times",
            "get_voltage_limits",
            "get_temperature_limits",
            "set_accelerations",
            "set_motion_times",
            "set_stall_detection_times",
            "set_stall_thresholds",
            "set_stall_hold_currents",
            "set_voltage_limits",
            "set_temperature_limits",
        )
    } <= services
    assert services.isdisjoint(
        {
            f"{root}/{name}"
            for name in (
                "save_parameters",
                "clear_faults",
                "enable",
                "disable",
                "calibrate",
            )
        }
    )
    assert states.isdisjoint(
        {
            f"{root}/state/{name}"
            for name in (
                "voltage_limits",
                "temperature_limits",
                "configured_speeds",
                "configured_accelerations",
            )
        }
    )
    assert commands.isdisjoint(
        {
            f"{root}/command/{name}"
            for name in (
                "voltage_limits",
                "temperature_limits",
                "accelerations",
                "motion_times",
            )
        }
    )
    assert f"{root}/command/torques" not in commands
    profile = runtime.capabilities
    assert (
        profile.telemetry_channel(TelemetrySemantic.TEMPERATURES).raw_unit
        == "degree_celsius"
    )
    assert (
        profile.telemetry_channel(TelemetrySemantic.TEMPERATURE_LIMITS).raw_unit
        == "degree_celsius"
    )


@pytest.mark.parametrize("action", ["read", "mode", "brs", "save"])
def test_a30_can_service_refuses_unsupported_operations_without_io(a30_node, action):
    node, runtime = a30_node
    result = node._can_configuration(
        ConfigureCAN.Request(action=action, mode="can", save=True),
        ConfigureCAN.Response(),
    )
    assert not result.success and "不支持" in result.message
    assert not runtime.read_count and not runtime.operations and not runtime.submissions
    assert runtime.stop_polling_count == 0
    assert node._active


@pytest.mark.parametrize("name", ("voltage_limits", "temperature_limits"))
@pytest.mark.parametrize("values", ([100] * 21, [100] * 20, [256] * 21))
def test_a30_limit_services_validate_and_route_sdk_commands(a30_node, name, values):
    node, runtime = a30_node
    response = node._interfaces.management._set_raw_values(
        name,
        SetRawValues.Request(raw=[float(v) for v in values], user_sequence=9),
        SetRawValues.Response(),
    )
    valid = len(values) == 21 and max(values) <= 255
    assert response.accepted is valid
    if valid:
        assert response.command_id > 0
        assert runtime.submissions == [(CommandSemantic(name), tuple(values))]
    else:
        assert response.error_code == "validation"
        assert not runtime.submissions
