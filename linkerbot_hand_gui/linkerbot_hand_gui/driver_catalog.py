"""Only named, typed public hand endpoints may be exposed to the browser."""

from linkerbot_hand_msgs import msg, srv

from .store import RAW_COMMANDS

_SETTINGS = (
    "motion_times",
    "stall_detection_times",
    "stall_thresholds",
    "stall_hold_torques",
    "limit_compensations",
    "position_kp",
    "position_kd",
    "torque_kd",
    "voltage_limits",
    "temperature_limits",
)
_READS = (
    *_SETTINGS,
    "angles",
    "configured_angles",
    "configured_torques",
    "configured_speeds",
    "configured_accelerations",
    "current_limits",
    "torques_limits",
)
_WRITES = (*_SETTINGS, "accelerations", "stall_hold_currents")
_OPERATIONS = ("enable", "disable", "calibrate", "clear_faults", "save_parameters")
SERVICES = {
    "get_device_info": srv.GetDeviceInfo,
    "get_sensor_info": srv.GetSensorInfo,
    "get_stall_protection": srv.GetStallProtection,
    "recover": srv.Recover,
    "can_configuration": srv.ConfigureCAN,
    **{name: srv.SubmitCommand for name in _OPERATIONS},
    **{f"get_{name}": srv.GetRawValues for name in _READS},
    **{f"set_{name}": srv.SetRawValues for name in _WRITES},
}
if hasattr(srv, "ForceSetAngles"):
    SERVICES["force_set_angles"] = srv.ForceSetAngles


def driver_interfaces(
    root, binding, description, identity, streams, publishers, subscribers, servers
):
    """Intersect driver-owned endpoints with this connection's capability tables."""
    verified = description.get("verified")
    o30 = description.get("model", "").upper() == "O30"
    supports_faults = (
        o30
        and description.get("protocol", "").lower() == "hop"
        and identity.get("protocol_version") == "0.0.4"
    )
    topics = list(binding.force_subscriptions)
    for kind, suffix, topic, _ in streams:
        package = kind.__module__.split(".")[0]
        if publishers.get(f"{root}/{suffix}") != [f"{package}/msg/{kind.__name__}"]:
            continue
        if topic == "faults" and not supports_faults:
            continue
        if kind is msg.HandStateTelemetry and topic not in binding.channels:
            continue
        topics.append(topic)

    services = []
    writers = {}
    for name, kind in SERVICES.items():
        if servers.get(f"{root}/{name}") != [
            f"linkerbot_hand_msgs/srv/{kind.__name__}"
        ]:
            continue
        if name in ("enable", "disable") and name not in description["actions"]:
            continue
        # The driver registers this service unconditionally, including on
        # legacy CAN, Modbus and A30 where even a read would be rejected.
        if kind is srv.ConfigureCAN and (
            description.get("protocol", "").lower() != "hop"
            or description.get("model", "").upper() not in ("L6", "O6", "O30")
        ):
            continue
        if (name == "force_set_angles" or (name == "clear_faults" and o30)) and (
            not verified or not supports_faults
        ):
            continue
        if kind is srv.GetRawValues and name[4:] not in binding.channels:
            continue
        if kind is srv.SetRawValues:
            semantic = name[4:]
            if not verified or not binding.command_ranges.get(semantic):
                continue
            writers[semantic] = binding.command_ranges[semantic]
        services.append(name)
    for semantic in RAW_COMMANDS:
        if (
            verified
            and binding.command_ranges.get(semantic)
            and subscribers.get(f"{root}/command/{semantic}")
            == ["linkerbot_hand_msgs/msg/HandRawCommand"]
        ):
            writers[semantic] = binding.command_ranges[semantic]
    return {
        "services": sorted(services),
        "topics": sorted(topics),
        "writers": writers,
        "channels": binding.channels,
    }
