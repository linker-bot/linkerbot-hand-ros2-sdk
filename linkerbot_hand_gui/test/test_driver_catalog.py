"""Check the GUI service catalog without constructing ROS nodes or transports."""

from types import SimpleNamespace

import pytest
from linkerbot_hand_gui.driver_catalog import driver_interfaces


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
