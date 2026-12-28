"""Translate the driver's polling parameters to browser state streams."""

import sys

# Keep the browser client independent of the driver's CAN and SDK packages.
FORCE_FIELDS = (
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
RATE_STREAMS = {
    "angles_hz": "angles",
    "speeds_hz": "measured_speeds",
    "temperature_hz": "temperatures",
    "current_hz": "currents",
    "faults_hz": "faults",
    "torques_hz": "torques",
    "voltage_hz": "voltages",
    "force_hz": "force",
    **{f"force_{field}_hz": f"force_{field}" for field in FORCE_FIELDS},
}
FORCE_RATES = tuple(name for name in RATE_STREAMS if name.startswith("force_"))
STREAM_RATES = {stream: name for name, stream in RATE_STREAMS.items()}
STREAM_RATES["joint_states"] = "angles_hz"


def checked_rates(updates, declared):
    """Accept only explicit, declared polling settings, never other driver rates."""
    if not isinstance(updates, dict) or not updates:
        raise ValueError("请指定要修改的查询频率")
    result = {}
    for name, value in updates.items():
        if name not in RATE_STREAMS or name not in declared:
            raise ValueError(f"驱动未提供查询参数: {name}")
        if type(value) not in (int, float) or not 0 <= value <= sys.float_info.max:
            raise ValueError("查询频率须为有限非负数，0 表示关闭")
        result[name] = float(value)
    return result


def check_force_rates(plan):
    if plan.get("force_hz", 0) > 0 and (
        plan.get("force_fn_hz", 0) > 0 or plan.get("force_fns_hz", 0) > 0
    ):
        raise ValueError(
            "force_hz 与 force_fn_hz、force_fns_hz 不能同时为正，请将冲突项设为 0"
        )


def check_channels(updates, topics, description, info):
    """Some devices report faults via diagnostics or discover sensors on demand."""
    available = set(topics or ())
    for sensor in description.get("sensors", ()):
        available.update(f"force_{f['semantic']}" for f in sensor.get("fields", ()))
    if description.get("tactile_state") == "undiscovered" or any(
        topic.startswith("force_") for topic in available
    ):
        available.add("force")
    if any(s["semantic"] == "faults" for s in description.get("streams", ())):
        available.add("faults")
    if (
        updates.get("faults_hz")
        and description.get("model", "").upper() == "O30"
        and (
            description.get("protocol", "").lower() != "hop"
            or not info
            or not info.identity_generation
            or info.identity_generation != description.get("connection_generation")
            or info.payload.get("protocol_version") != "0.0.4"
        )
    ):
        raise ValueError("O30 故障查询需要当前连接确认 HOP 0.0.4")
    for key, rate in updates.items():
        stream = RATE_STREAMS[key]
        if rate and stream not in available:
            raise ValueError(f"当前设备未提供查询通道: {stream}")


def shortcut_rates(current, saved, angles, force, angles_hz, force_hz):
    """The legacy two switches affect only the corresponding rate groups."""
    if type(angles) is not bool or type(force) is not bool:
        raise ValueError("查询开关必须是布尔值")
    updates = {}
    if "angles_hz" in current:
        updates["angles_hz"] = (
            (angles_hz or saved.get("angles_hz", 50.0)) if angles else 0.0
        )
    if force_hz is not None:
        # Explicit legacy aggregate rate replaces the previous tactile plan.
        saved = {"force_hz": force_hz}
    for key in FORCE_RATES:
        if key in current:
            updates[key] = saved.get(key, 0.0) if force else 0.0
    if force and not any(updates.get(k, 0) > 0 for k in FORCE_RATES):
        updates["force_hz"] = 30.0
    return updates


def query_disabled(stream, rates, description):
    if stream in ("force", "tactile", "tactile_sensors"):
        declared = [rates[key] for key in FORCE_RATES if key in rates]
        return bool(declared) and not any(declared)
    key = STREAM_RATES.get(stream)
    if key is None:
        return False
    if key in FORCE_RATES:
        # L20 CAN and HOP share a descriptor query. L20 Modbus and L20Lite
        # have separate FN and FNS reads despite exposing the same field names.
        protocol = str(description.get("protocol", "")).lower()
        if (
            protocol == "hop"
            or (protocol == "legacy" and description.get("model") == "L20")
            or key not in rates
        ):
            return query_disabled("force", rates, description)
        if stream in ("force_fn", "force_fns") and rates.get("force_hz", 0) > 0:
            return False
    return rates.get(key) == 0


def mark_resumed_samples(device, rates):
    """A resumed stream's cached sample is still historical until replaced."""
    description = device.description or {}
    for name, sample in device.samples.items():
        if (
            query_disabled(name, device.connection, description)
            or (name == "angles" and device.connection.get("polling_uncertain"))
        ) and not query_disabled(name, rates, description):
            if name == "angles":
                device.angles_before_polling = sample
            else:
                device.samples_before_polling[name] = sample
