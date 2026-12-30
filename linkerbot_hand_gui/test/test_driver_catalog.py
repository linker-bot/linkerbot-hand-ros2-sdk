"""Check the GUI service catalog without constructing ROS nodes or transports."""

from types import SimpleNamespace

import pytest
from linkerbot_hand_gui.driver_catalog import driver_interfaces


def test_o30_threshold_services_and_twenty_writer_ranges_follow_native_capabilities():
    from linkerbot_hand import CommandSemantic, TelemetrySemantic
    from linkerbot_hand.capabilities.registry import get_declared_capabilities

    caps = get_declared_capabilities("O30", side="right")
    command = caps.command(CommandSemantic.STALL_THRESHOLDS)
    telemetry = caps.telemetry_channel(TelemetrySemantic.STALL_THRESHOLDS)
    assert command is not None and telemetry is not None
    binding = SimpleNamespace(
        force_subscriptions={},
        channels={"stall_thresholds": telemetry.channels},
        command_ranges={
            "stall_thresholds": tuple(command.range_for(i) for i in range(20))
        },
    )
    interfaces = driver_interfaces(
        root="/o30",
        binding=binding,
        description={
            "model": "O30",
            "protocol": "hop",
            "verified": True,
            "actions": [],
        },
        identity={},
        streams=(),
        publishers={},
        subscribers={},
        servers={
            "/o30/get_stall_thresholds": ["linkerbot_hand_msgs/srv/GetRawValues"],
            "/o30/set_stall_thresholds": ["linkerbot_hand_msgs/srv/SetRawValues"],
            "/o30/get_stall_protection": ["linkerbot_hand_msgs/srv/GetStallProtection"],
        },
    )
    assert set(interfaces["services"]) == {
        "get_stall_thresholds",
        "set_stall_thresholds",
        "get_stall_protection",
    }
    assert len(interfaces["writers"]["stall_thresholds"]) == 20
    assert tuple(interfaces["channels"]["stall_thresholds"]) == caps.joint_names


@pytest.mark.parametrize(
    "model,protocol,available",
    [
        ("L6", "hop", True),
        ("O6", "hop", True),
        ("O6B", "hop", False),
        ("O30", "hop", True),
        ("A30", "hop", False),
        ("L6", "legacy", False),
        ("O6", "legacy", False),
        ("L6", "modbus_rtu", False),
        ("L30", "legacy", False),
    ],
)
def test_advertised_can_configuration_requires_a_supported_profile(
    model, protocol, available
):
    # The driver advertises ConfigureCAN even for profiles that cannot read it.
    binding = SimpleNamespace(force_subscriptions={}, channels={}, command_ranges={})
    services = driver_interfaces(
        root="/hand",
        binding=binding,
        description={"model": model, "protocol": protocol, "verified": True},
        identity={},
        streams=(),
        publishers={},
        subscribers={},
        servers={
            "/hand/can_configuration": ["linkerbot_hand_msgs/srv/ConfigureCAN"],
            "/hand/recover": ["linkerbot_hand_msgs/srv/Recover"],
        },
    )["services"]
    assert ("can_configuration" in services) is available
    assert "recover" in services
