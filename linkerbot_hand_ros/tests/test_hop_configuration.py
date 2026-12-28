"""HOP profiles must survive manual and discovered ROS construction without I/O."""

from dataclasses import replace
from unittest.mock import Mock

import pytest
import rclpy
from fakes_v1 import DeviceBuilder
from linkerbot_hand import (
    SUPPORTED_MODELS,
    CommandStage,
    HandSide,
    ProtocolKind,
    TelemetrySemantic,
    TransportKind,
    ValidationError,
)
from linkerbot_hand.api.can_configuration import CANConfiguration
from linkerbot_hand.discovery import DiscoveryAddress, DiscoveryConfig
from linkerbot_hand_ros.can_settings import configure_can
from linkerbot_hand_ros.discovery_deployment import (
    deployment_from_selection,
    load_deployment,
    save_deployment,
    select_hands,
)
from linkerbot_hand_ros.driver_config import (
    IDENTITY_PARAMETERS,
    read_driver_configuration,
)
from linkerbot_hand_ros.node import LinkerbotHandNode
from linkerbot_hand_ros.parameter_updates import PARAMETER_DEFAULTS
from linkerbot_hand_ros.transport_config import VendorCANFDConfiguration
from linkerbot_hand_ros.transport_factory import TransportFactories, create_hand_device
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from test_discovery_launch import _hand_launch
from test_discovery_startup import _candidate, _partial, _report
from test_transport_factory import ConstructorSpy, NoIOTransport

from linkerbot_hand_msgs.srv import ConfigureCAN

HOP_MODELS = ("L6", "O6", "O30") + (("O6B",) if "O6B" in SUPPORTED_MODELS else ())


def parameters(**updates):
    return {**PARAMETER_DEFAULTS, **updates}


@pytest.mark.parametrize("model", HOP_MODELS)
@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("wire", ["can", "can_fd"])
def test_manual_hop_profile_reaches_real_sdk_and_transport_without_io(
    model, side, wire
):
    values = parameters(
        model=model,
        side=side,
        protocol="hop",
        hop_transport=wire,
        hop_request_id=0x123,
        force_fn_hz=10.0,
    )
    config = read_driver_configuration(values.__getitem__)
    transport = NoIOTransport()
    classic = ConstructorSpy(result=transport)
    fd = ConstructorSpy(result=transport)
    device = create_hand_device(
        config, transport_factories=TransportFactories(classic, fd, ConstructorSpy())
    )
    try:
        caps = device._get_profile()
        assert caps.protocol is ProtocolKind.HOP
        assert caps.transport.kind is TransportKind(wire)
        assert config.device_config.hop_request_id == 0x123
        assert config.declared_capabilities.telemetry_supported(TelemetrySemantic.FORCE)
        assert len(classic.calls) == (wire == "can")
        assert len(fd.calls) == (wire == "can_fd")
        assert transport.io_calls == 0
    finally:
        device.close()


@pytest.mark.parametrize(
    "model,protocol,wire",
    [
        ("L6", ProtocolKind.LEGACY, TransportKind.CAN),
        ("O6", ProtocolKind.LEGACY, TransportKind.CAN),
        ("O30", ProtocolKind.HOP, TransportKind.CAN_FD),
    ],
)
def test_default_protocol_and_transport_remain_compatible(model, protocol, wire):
    config = read_driver_configuration(parameters(model=model).__getitem__)
    assert config.declared_capabilities.protocol is protocol
    assert config.declared_capabilities.transport.kind is wire
    assert config.device_config.hop_request_id is None


@pytest.mark.parametrize(
    "updates",
    [
        {"protocol": "invalid"},
        {"protocol": True},
        {"hop_transport": "canfd"},
        {"hop_transport": None},
        {"hop_request_id": True},
        {"hop_request_id": -2},
        {"hop_request_id": 0x3FF},
        {"hop_brs": 1},
        {"hop_transport": "can", "hop_brs": True},
        {"model": "L6", "protocol": "legacy", "hop_transport": "can"},
        {"protocol": "legacy", "hop_request_id": 1},
    ],
)
def test_invalid_hop_configuration_rejected_before_construction(updates):
    with pytest.raises(ValidationError):
        read_driver_configuration(
            parameters(**{"model": "O6", "protocol": "hop", **updates}).__getitem__
        )


def hop_candidate(model, wire, brs=False):
    base = _candidate(model, HandSide.RIGHT)
    channel = replace(
        base.channel,
        probe_protocols=(wire,),
        kind=wire,
        data_bitrate=None if wire is TransportKind.CAN else 5_000_000,
    )
    return replace(
        base,
        channel=channel,
        wire_protocol=wire,
        hop_brs=brs,
        address=DiscoveryAddress("hop_endpoint", 0x123, 0x523, False),
        transport=replace(base.transport, kind=wire, data_bitrate=channel.data_bitrate),
    )


@pytest.mark.parametrize("model", HOP_MODELS)
@pytest.mark.parametrize(
    "wire,brs",
    [
        (TransportKind.CAN, False),
        (TransportKind.CAN_FD, False),
        (TransportKind.CAN_FD, True),
    ],
)
def test_discovered_node_uses_full_sdk_recipe_and_locks_static_parameters(
    model, wire, brs
):
    candidate = hop_candidate(model, wire, brs)
    rclpy.init()
    node = LinkerbotHandNode(discovery_candidate=candidate)
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        config = node._configuration
        assert config.model == model
        assert config.declared_capabilities.protocol.value == "hop"
        assert not hasattr(candidate, "capabilities")
        assert config.device_config.hop_request_id == 0x123
        assert config.device_config.hop_transport is wire
        assert config.device_config.hop_brs is brs
        assert node._device._get_profile().protocol is ProtocolKind.HOP
        assert node._device._get_profile().transport.kind is wire
        assert not node._device.get_health().connected
        result = node.set_parameters_atomically([Parameter("hop_request_id", value=1)])
        assert not result.successful and "cleanup" in result.reason
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("model", HOP_MODELS)
def test_hop_explicit_side_reuses_original_partial_candidate(model):
    candidate = replace(
        _partial(hop_candidate(model, TransportKind.CAN)), reported_side=None
    )
    selected = select_hands(
        DiscoveryConfig(),
        single_namespace="",
        single_side="right",
        scan=lambda _: _report(candidate),
    )
    binding = deployment_from_selection(DiscoveryConfig(), selected, False)
    selected = select_hands(
        DiscoveryConfig(),
        deployment=binding,
        scan=lambda _: _report(candidate),
    )
    assert selected[0].candidate is candidate
    assert selected[0].binding.match["side"] == "right"
    assert "reported_side" not in selected[0].binding.match
    device = candidate.create_hand_device(side=selected[0].binding.match["side"])
    try:
        assert device._get_profile().side is HandSide.RIGHT
        assert device._get_profile().model == model
    finally:
        device.close()


@pytest.mark.parametrize("model", HOP_MODELS)
def test_discovery_selection_and_persisted_binding_validate_hop_tactile(
    model, tmp_path
):
    candidate = hop_candidate(model, TransportKind.CAN)
    selected = select_hands(
        DiscoveryConfig(),
        scan=lambda _: _report(candidate),
        emit=lambda _: None,
        parameters={"force_fn_hz": 10.0},
    )
    assert selected[0].binding.parameters["force_fn_hz"] == 10.0
    assert not IDENTITY_PARAMETERS.intersection(selected[0].binding.parameters)
    deployment = deployment_from_selection(DiscoveryConfig(), selected, True)
    path = tmp_path / "hop.yaml"
    save_deployment(path, deployment)
    loaded = load_deployment(path)
    assert loaded.hands[0].parameters["force_fn_hz"] == 10.0
    assert loaded.hands[0].match["model"] == model
    assert loaded.hands[0].match["wire_protocol"] == "can"


@pytest.mark.parametrize(
    "name,value",
    [
        ("protocol", "hop"),
        ("hop_transport", "can"),
        ("hop_request_id", "1"),
        ("hop_brs", "true"),
    ],
)
def test_discovery_launch_rejects_manual_hop_overrides(name, value):
    with pytest.raises(ValueError, match="explicit manual parameters"):
        _hand_launch({"discover": "true", name: value})


@pytest.mark.parametrize("model", HOP_MODELS)
@pytest.mark.parametrize("wire", ["can", "can_fd"])
def test_vendor_adapter_constructs_hop_without_io(model, wire):
    config = read_driver_configuration(
        parameters(
            model=model,
            protocol="hop",
            hop_transport=wire,
            transport_json='{"backend":"vendor_canfd"}',
        ).__getitem__
    )
    transport = NoIOTransport()
    vendor = ConstructorSpy(result=transport)
    device = create_hand_device(
        config,
        transport_factories=TransportFactories(
            ConstructorSpy(), ConstructorSpy(), vendor
        ),
    )
    try:
        assert device._get_profile().transport.kind is TransportKind(wire)
        assert len(vendor.calls) == 1
        assert transport.io_calls == 0
    finally:
        device.close()


@pytest.mark.parametrize("model", ["L6", "O6", "O30"])
@pytest.mark.parametrize("source,target", [("can_fd", "can"), ("can", "can_fd")])
@pytest.mark.parametrize("vendor", [False, True])
def test_mode_service_reconnects_verifies_and_saves(
    model, source, target, vendor, monkeypatch
):
    config = read_driver_configuration(
        parameters(model=model, protocol="hop", hop_transport=source).__getitem__
    )
    if vendor:
        config = replace(config, transport=VendorCANFDConfiguration())
    caps = config.declared_capabilities
    caps = replace(
        caps,
        identity=replace(caps.identity, verified=True, serial_number="actual-device"),
    )
    before = CANConfiguration(
        1, 2 if source == "can_fd" else 1, False, 1_000_000, 5_000_000
    )
    expected = replace(before, interface_type=2 if target == "can_fd" else 1)
    device, alternate = Mock(), Mock()
    device._get_profile.return_value = caps
    alternate._get_profile.return_value = replace(
        caps, transport=replace(caps.transport, kind=TransportKind(target))
    )
    device.get_can_configuration.return_value = before
    alternate.get_can_configuration.return_value = expected
    alternate.save_parameters.return_value.wait.return_value = CommandStage.ACKNOWLEDGED
    factory = Mock(return_value=alternate)
    monkeypatch.setattr("linkerbot_hand_ros.can_settings.create_hand_device", factory)
    adopt = Mock()
    response = ConfigureCAN.Response()
    configure_can(
        device,
        config,
        None,
        ConfigureCAN.Request(
            action="mode", mode=target, save=True, serial_number="actual-device"
        ),
        response,
        adopt,
    )
    device.stop_polling.assert_called_once()
    device.set_can_mode.assert_called_once_with(target)
    alternate.open.assert_called_once()
    alternate.get_can_configuration.assert_called_once()
    alternate.save_parameters.assert_called_once()
    adopt.assert_called_once()
    result_config = factory.call_args.args[0]
    assert result_config.declared_capabilities.model == model
    assert result_config.device_config.hop_transport is TransportKind(target)
    assert response.can_switch_mode and response.saved
    assert response.mode == response.active_mode == target


def test_brs_write_changes_device_register_not_host_tx_policy():
    configuration = read_driver_configuration(
        parameters(model="O30", hop_brs=False).__getitem__
    )
    caps = configuration.declared_capabilities
    caps = replace(
        caps, identity=replace(caps.identity, verified=True, serial_number="hand")
    )
    before = CANConfiguration(1, 2, False, 1_000_000, 5_000_000)
    device = Mock()
    device._get_profile.return_value = caps
    device.get_can_configuration.side_effect = [before, replace(before, brs=True)]
    adopt = Mock()
    result = ConfigureCAN.Response()
    configure_can(
        device,
        configuration,
        None,
        ConfigureCAN.Request(action="brs", brs=True, serial_number="hand"),
        result,
        adopt,
    )
    assert result.brs
    device.set_can_brs.assert_called_once_with(True)
    adopt.assert_called_once_with(device, configuration)
    assert not configuration.device_config.hop_brs


@pytest.mark.parametrize(
    "outcome",
    ["success", "identity", "fallback_identity", "readback", "activate", "write"],
)
def test_switch_requires_verified_owner_and_preserves_new_route(monkeypatch, outcome):
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(
        device_factory=builder,
        parameter_overrides=[
            Parameter("model", value="O30"),
            Parameter("protocol", value="hop"),
            Parameter("hop_transport", value="can_fd"),
            Parameter(
                "transport_json",
                value='{"backend":"socketcan","channel":"can0","data_bitrate":5000000}',
            ),
        ],
    )
    before = CANConfiguration(1, 2, False, 1_000_000, 5_000_000)
    after = replace(before, interface_type=1)

    def set_serial(serial):
        runtime = builder.latest_runtime
        caps = runtime.capabilities
        runtime.capabilities = replace(
            caps, identity=replace(caps.identity, serial_number=serial)
        )

    def alternate(configuration, **_):
        hand = builder(configuration)
        original_open = hand.open

        def open_hand():
            if outcome == "fallback_identity":
                raise RuntimeError("old mode still in effect")
            original_open()
            set_serial("wrong" if outcome == "identity" else "original")

        monkeypatch.setattr(hand, "open", open_hand)
        monkeypatch.setattr(
            hand,
            "get_can_configuration",
            lambda: before if outcome == "readback" else after,
        )
        return hand

    monkeypatch.setattr("linkerbot_hand_ros.can_settings.create_hand_device", alternate)
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        set_serial("original")
        original = node._device
        runtime = builder.latest_runtime
        monkeypatch.setattr(original, "get_can_configuration", lambda: before)
        old_token = node._interfaces.commands._activation

        def write(mode):
            assert mode == "can"
            assert not node._active and not node._interfaces._gate.open
            assert not node._interfaces._state_worker.active
            original.close()
            if outcome == "write":
                raise RuntimeError("write interrupted")
            if outcome == "fallback_identity":
                runtime.capabilities = replace(
                    runtime.capabilities,
                    identity=replace(
                        runtime.capabilities.identity, serial_number="wrong"
                    ),
                )

        monkeypatch.setattr(original, "set_can_mode", write)
        if outcome == "activate":
            monkeypatch.setattr(
                node._interfaces,
                "activate",
                Mock(side_effect=RuntimeError("activation failed")),
            )
        result = node._can_configuration(
            ConfigureCAN.Request(action="mode", mode="can", serial_number="original"),
            ConfigureCAN.Response(),
        )
        assert len(runtime.polling_plans) == 1
        if outcome != "success":
            assert not result.success and "cleanup" in result.message
            assert not node._active
            assert not node._interfaces._state_worker.active
            assert all(
                not f.runtime.health.connected
                for f in builder.runtime_factories
                if f.runtime is not None
            )
            if outcome == "fallback_identity":
                assert "序列号" in result.message
            assert node.trigger_activate() == TransitionCallbackReturn.FAILURE
            assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
            return
        assert result.success, result.message
        assert node._active and node._interfaces._gate.open
        node._interfaces.commands._route(
            lambda: pytest.fail("old subscription"), old_token
        )
        assert node.get_parameter("hop_transport").value == "can"
        assert node._interfaces.snapshot.connection_generation == 2
        assert node.set_parameters_atomically(
            [Parameter("angles_hz", value=12.0)]
        ).successful
        assert node._configuration.device_config.hop_transport is TransportKind.CAN
        assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert builder.calls[-1].device_config.hop_transport is TransportKind.CAN
        assert builder.calls[-1].transport.data_bitrate is None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
