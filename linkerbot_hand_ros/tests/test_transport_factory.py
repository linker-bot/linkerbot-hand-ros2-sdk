from dataclasses import dataclass, field

import pytest
from linkerbot_hand import HandDevice, ValidationError
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.driver_config import read_driver_configuration
from linkerbot_hand_ros.transport_config import (
    PythonCANConfiguration,
    SocketCANConfiguration,
    VendorCANFDConfiguration,
)
from linkerbot_hand_ros.transport_factory import (
    TransportFactories,
    create_hand_device,
    create_transport,
)


@dataclass
class ConstructorSpy:
    calls: list[tuple[tuple[object, ...], dict[str, object]]] = field(
        default_factory=list
    )
    result: object = field(default_factory=object)

    def __call__(self, *args, **kwargs):
        self.calls.append((args, kwargs))
        return self.result


class NoIOTransport:
    def __init__(self):
        self.io_calls = 0

    def open(self):
        self.io_calls += 1
        raise AssertionError("configure must not open a transport")

    def send(self, *_args, **_kwargs):
        self.io_calls += 1
        raise AssertionError("configure must not send")

    def receive(self, *_args, **_kwargs):
        self.io_calls += 1
        raise AssertionError("configure must not receive")


def _capabilities(model="L6"):
    return get_declared_capabilities(
        model,
        **({} if model == "L30" else {"side": "left"}),
    )


def _driver_parameters(**overrides):
    values = {
        "protocol": "",
        "hop_transport": "",
        "hop_request_id": -1,
        "hop_brs": False,
        "o30_tactile_batch_reads": True,
        "modbus_slave_id": 1,
        "modbus_matrix_rows": 0,
        "modbus_matrix_columns": 0,
        "model": "l6",
        "side": "left",
        "transport_json": '{"backend":"socketcan","channel":"can0"}',
        "command_rate_hz": 250.0,
        "discrete_queue_capacity": 16,
        "mailbox_capacity": 256,
        "route_queue_capacity": 256,
        "identity_timeout_s": 0.2,
        "transaction_timeout_s": 0.0,
        "shutdown_timeout_s": 2.0,
        "auto_reconnect": False,
        "reconnect_initial_delay_s": 0.1,
        "reconnect_max_delay_s": 2.0,
        "recovery_max_attempts": 3,
        "recovery_timeout_s": 5.0,
        "recovery_retry_delay_s": 0.2,
        "publish_rate_hz": 100.0,
        "diagnostic_rate_hz": 1.0,
        "angles_hz": 100.0,
        "angle_feedback": "adaptive",
        "speeds_hz": 0.0,
        "force_hz": 0.0,
        **{
            f"force_{name}_hz": 0.0
            for name in (
                "fn",
                "fns",
                "ft",
                "fts",
                "fd",
                "fds",
                "px",
                "xyz",
                "xs",
                "ys",
                "zs",
                "t",
                "x",
                "y",
                "z",
            )
        },
        "temperature_hz": 0.0,
        "current_hz": 0.0,
        "faults_hz": 0.0,
        "torques_hz": 0.0,
        "voltage_hz": 0.0,
    }
    values.update(overrides)
    return values


@pytest.mark.parametrize(
    "configuration,expected_args",
    (
        (SocketCANConfiguration("can1"), ("can1", "socketcan")),
        (PythonCANConfiguration("PCAN_USBBUS1", "pcan"), ("PCAN_USBBUS1", "pcan")),
    ),
)
def test_classic_backends_use_model_bitrate_without_opening(
    configuration, expected_args
):
    classic = ConstructorSpy(result=NoIOTransport())
    socketcan_fd = ConstructorSpy()
    vendor = ConstructorSpy()

    transport = create_transport(
        configuration,
        _capabilities("L6"),
        factories=TransportFactories(classic, socketcan_fd, vendor),
    )

    assert transport is classic.result
    assert classic.calls == [(expected_args, {"bitrate": 1_000_000})]
    assert not socketcan_fd.calls
    assert not vendor.calls
    assert transport.io_calls == 0


def test_socketcan_fd_uses_model_declared_bitrates():
    classic = ConstructorSpy()
    socketcan_fd = ConstructorSpy(result=NoIOTransport())

    create_transport(
        SocketCANConfiguration("can0"),
        _capabilities("L30"),
        factories=TransportFactories(classic, socketcan_fd, ConstructorSpy()),
    )

    assert socketcan_fd.calls == [
        (
            ("can0",),
            {
                "bitrate": 1_000_000,
                "data_bitrate": 5_000_000,
                "auto_reconfigure": False,
                "receive_own_messages": False,
            },
        )
    ]
    assert not classic.calls


@dataclass
class LinkReaderSpy:
    """Stands in for reading the data bitrate a SocketCAN link is running."""

    observed: int | None = None
    channels: list[str] = field(default_factory=list)

    def __call__(self, channel: str) -> int | None:
        self.channels.append(channel)
        return self.observed


def test_o30_accepts_any_data_bitrate_when_unconstrained():
    # O30 is BRS off (capability data_bitrate is None); any dbitrate is allowed
    # and passed through. The link reader is injected so the expectation does not
    # depend on whatever CAN interfaces this host happens to have.
    for configured, expected in (
        (5_000_000, 5_000_000),
        (7_000_000, 7_000_000),
    ):
        socketcan_fd = ConstructorSpy(result=NoIOTransport())
        link = LinkReaderSpy(observed=2_000_000)
        create_transport(
            SocketCANConfiguration("can0", data_bitrate=configured),
            _capabilities("O30"),
            factories=TransportFactories(
                ConstructorSpy(), socketcan_fd, ConstructorSpy(), link
            ),
        )
        assert socketcan_fd.calls[0][1]["bitrate"] == 1_000_000
        assert socketcan_fd.calls[0][1]["data_bitrate"] == expected
        # An explicit request is authoritative; the link is not consulted.
        assert link.channels == []


def test_unconstrained_profile_adopts_the_rate_the_link_is_running():
    """Inventing a rate breaks a correctly configured non-5M bus.

    SocketCAN asserts the requested data bitrate against the link and refuses to
    open on a mismatch. A profile that leaves the data phase unconstrained works
    at any rate, so the rate the link actually runs has to be adopted rather than
    a fixed default substituted.
    """

    socketcan_fd = ConstructorSpy(result=NoIOTransport())
    link = LinkReaderSpy(observed=2_000_000)

    create_transport(
        SocketCANConfiguration("can7"),
        _capabilities("O30"),
        factories=TransportFactories(
            ConstructorSpy(), socketcan_fd, ConstructorSpy(), link
        ),
    )

    assert link.channels == ["can7"]
    assert socketcan_fd.calls[0][1]["data_bitrate"] == 2_000_000


def test_unconstrained_profile_falls_back_to_the_recommended_rate():
    # Link absent, down, or reporting nothing: keep the recommended 5 Mbit so the
    # transport still emits its "channel is not configured, run ip link set ..."
    # guidance instead of a rate-mismatch error.
    socketcan_fd = ConstructorSpy(result=NoIOTransport())
    link = LinkReaderSpy(observed=None)

    create_transport(
        SocketCANConfiguration("can0"),
        _capabilities("O30"),
        factories=TransportFactories(
            ConstructorSpy(), socketcan_fd, ConstructorSpy(), link
        ),
    )

    assert link.channels == ["can0"]
    assert socketcan_fd.calls[0][1]["data_bitrate"] == 5_000_000


def test_declared_data_bitrate_is_still_strict_and_ignores_the_link():
    # A profile that does declare a data bitrate keeps the strict contract: the
    # declared value wins and the link is never inspected.
    socketcan_fd = ConstructorSpy(result=NoIOTransport())
    link = LinkReaderSpy(observed=2_000_000)

    create_transport(
        SocketCANConfiguration("can0"),
        _capabilities("L30"),
        factories=TransportFactories(
            ConstructorSpy(), socketcan_fd, ConstructorSpy(), link
        ),
    )

    assert link.channels == []
    assert socketcan_fd.calls[0][1]["data_bitrate"] == 5_000_000


def test_vendor_canfd_does_not_consult_the_link():
    # The vendor adapter is configured by these values rather than validated
    # against an existing Linux link, so the recommended default stays correct
    # there and no link inspection happens.
    vendor = ConstructorSpy(result=NoIOTransport())
    link = LinkReaderSpy(observed=2_000_000)

    create_transport(
        VendorCANFDConfiguration(device_index=0, channel_index=0),
        _capabilities("O30"),
        factories=TransportFactories(ConstructorSpy(), ConstructorSpy(), vendor, link),
    )

    assert link.channels == []
    assert vendor.calls[0][1]["config"].dat_baud == 5_000_000


@pytest.mark.parametrize("model", ("L6", "O6", "L20Lite", "L20"))
@pytest.mark.parametrize(
    "configuration",
    (
        SocketCANConfiguration("can0", nominal_bitrate=500_000),
        PythonCANConfiguration("PCAN_USBBUS1", "pcan", nominal_bitrate=500_000),
    ),
)
def test_fixed_nominal_bitrate_rejects_conflicts_before_constructing_transport(
    model, configuration
):
    spies = [ConstructorSpy() for _ in range(3)]
    with pytest.raises(ValidationError, match="nominal_bitrate .* conflicts"):
        create_transport(
            configuration, _capabilities(model), factories=TransportFactories(*spies)
        )
    assert not any(spy.calls for spy in spies)


def test_transport_factory_rejects_bitrate_and_backend_conflicts():
    with pytest.raises(ValidationError, match="conflicts with L30 capability"):
        create_transport(
            SocketCANConfiguration("can0", data_bitrate=1_000_000),
            _capabilities("L30"),
            factories=TransportFactories(
                ConstructorSpy(), ConstructorSpy(), ConstructorSpy()
            ),
        )

    with pytest.raises(ValidationError, match="only valid for classic CAN"):
        create_transport(
            PythonCANConfiguration("can0", "socketcan"),
            _capabilities("L30"),
            factories=TransportFactories(
                ConstructorSpy(), ConstructorSpy(), ConstructorSpy()
            ),
        )

    with pytest.raises(ValidationError, match="only valid for CAN FD"):
        create_transport(
            VendorCANFDConfiguration(),
            _capabilities("L6"),
            factories=TransportFactories(
                ConstructorSpy(), ConstructorSpy(), ConstructorSpy()
            ),
        )


def test_vendor_canfd_preserves_adapter_configuration():
    vendor = ConstructorSpy(result=NoIOTransport())
    transport = create_transport(
        VendorCANFDConfiguration(
            device_index=2,
            channel_index=1,
            library_path="/opt/linker/libcanbus.so",
            frame_type=0x0C,
        ),
        _capabilities("L30"),
        factories=TransportFactories(ConstructorSpy(), ConstructorSpy(), vendor),
    )

    assert transport is vendor.result
    args, kwargs = vendor.calls[0]
    assert args == (2, 1, "/opt/linker/libcanbus.so")
    assert kwargs["config"].nom_baud == 1_000_000
    assert kwargs["config"].dat_baud == 5_000_000
    assert kwargs["config"].frame_type == 0x0C


def test_hand_device_construction_performs_zero_transport_io():
    no_io_transport = NoIOTransport()
    classic = ConstructorSpy(result=no_io_transport)
    configuration = read_driver_configuration(_driver_parameters().__getitem__)

    hand = create_hand_device(
        configuration,
        transport_factories=TransportFactories(
            classic, ConstructorSpy(), ConstructorSpy()
        ),
    )

    assert isinstance(hand, HandDevice)
    assert hand._get_profile().model == "L6"
    assert hand.get_health().connected is False
    assert hand.get_snapshot().connection_generation == 0
    assert no_io_transport.io_calls == 0


@pytest.mark.parametrize("protocol", ["", "legacy"])
def test_l30_device_factory_preserves_automatic_or_explicit_binding(protocol):
    configuration = read_driver_configuration(
        _driver_parameters(
            model="l30",
            side="",
            protocol=protocol,
            transport_json=(
                '{"backend":"vendor_canfd","device_index":0,"channel_index":0}'
            ),
        ).__getitem__
    )
    device = ConstructorSpy(result=object())

    result = create_hand_device(
        configuration,
        transport_factories=TransportFactories(
            ConstructorSpy(), ConstructorSpy(), ConstructorSpy()
        ),
        device_factory=device,
    )

    assert result is device.result
    _args, kwargs = device.calls[0]
    assert kwargs["model"] == "L30"
    assert kwargs["protocol"] == (
        configuration.declared_capabilities.protocol if protocol else None
    )
    assert "side" not in kwargs


def test_equivalent_real_transport_descriptors_share_the_same_pool_key():
    first = create_transport(SocketCANConfiguration("can9"), _capabilities("L6"))
    second = create_transport(SocketCANConfiguration("can9"), _capabilities("L6"))

    assert first is not second
    assert first.pool_key == second.pool_key
