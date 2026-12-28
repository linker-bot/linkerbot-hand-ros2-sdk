"""Validate lifecycle-aware ROS parameter updates without device I/O."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass

from linkerbot_hand.capabilities.types import DeviceCapabilities
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.lifecycle import LifecycleNode
from rclpy.parameter import Parameter

from .driver_config import (
    DRIVER_PARAMETERS,
    RUNTIME_RATE_PARAMETERS,
    STATIC_PARAMETERS,
    DriverConfiguration,
    read_driver_configuration,
)

PARAMETER_DEFAULTS = {
    "publish_joint_states": False,
    "publish_command_history": False,
    "model": "l6",
    "side": "left",
    "protocol": "",
    "hop_transport": "",
    "hop_request_id": -1,
    "hop_brs": False,
    "o30_tactile_batch_reads": True,
    "modbus_slave_id": 1,
    "modbus_matrix_rows": 0,
    "modbus_matrix_columns": 0,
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
    "diagnostics_verbose": False,
    "angles_hz": 100.0,
    "angle_feedback": "adaptive",
    "speeds_hz": 0.0,
    "force_hz": 0.0,
    "force_fn_hz": 0.0,
    "force_fns_hz": 0.0,
    "force_ft_hz": 0.0,
    "force_fts_hz": 0.0,
    "force_fd_hz": 0.0,
    "force_fds_hz": 0.0,
    "force_px_hz": 0.0,
    "force_xyz_hz": 0.0,
    "force_xs_hz": 0.0,
    "force_ys_hz": 0.0,
    "force_zs_hz": 0.0,
    "force_t_hz": 0.0,
    "force_x_hz": 0.0,
    "force_y_hz": 0.0,
    "force_z_hz": 0.0,
    "temperature_hz": 0.0,
    "current_hz": 0.0,
    "faults_hz": 0.0,
    "torques_hz": 0.0,
    "voltage_hz": 0.0,
}


@dataclass(frozen=True, slots=True)
class ParameterUpdate:
    """Validation result and optional configured-state rate replacement."""

    result: SetParametersResult
    configuration: DriverConfiguration | None = None


def declare_driver_parameters(
    node: LifecycleNode, *, defaults: Mapping[str, object] | None = None
) -> None:
    """Declare the HandDevice parameter surface."""

    for name, value in PARAMETER_DEFAULTS.items():
        if name == "side" and node.get_parameter("model").value.strip().lower() in (
            "l30",
            "a30",
        ):
            # Keep explicit overrides distinct from omitted sides during setup.
            value = ""
        node.declare_parameter(
            name,
            (defaults or {}).get(name, value),
            ParameterDescriptor(read_only=name == "publish_joint_states"),
        )


def prepare_parameter_update(
    parameters: list[Parameter],
    configuration: DriverConfiguration | None,
    *,
    read_parameter: Callable[[str], object],
    error_text: Callable[[BaseException], str],
    discovered_capabilities: DeviceCapabilities | None = None,
) -> ParameterUpdate:
    """Validate a proposed atomic update without applying runtime effects."""

    proposed = {
        parameter.name: parameter.value
        for parameter in parameters
        if parameter.name in DRIVER_PARAMETERS
    }
    static_updates = set(proposed).intersection(STATIC_PARAMETERS)
    if configuration is not None and static_updates:
        names = ", ".join(sorted(static_updates))
        return ParameterUpdate(
            SetParametersResult(
                successful=False,
                reason=f"static parameters require cleanup before update: {names}",
            )
        )
    if configuration is None and proposed:
        try:
            read_driver_configuration(
                lambda name: proposed.get(name, read_parameter(name)),
                discovered_capabilities=discovered_capabilities,
            )
        except Exception as error:  # noqa: BLE001 - parameter boundary
            return ParameterUpdate(
                SetParametersResult(successful=False, reason=error_text(error))
            )
        return ParameterUpdate(SetParametersResult(successful=True))

    updates = {
        name: value
        for name, value in proposed.items()
        if name in RUNTIME_RATE_PARAMETERS
    }
    if not updates:
        return ParameterUpdate(SetParametersResult(successful=True))
    if configuration is None:
        return ParameterUpdate(
            SetParametersResult(
                successful=False,
                reason="driver configuration is unavailable",
            )
        )
    try:
        updated = configuration.with_runtime_rates(updates)
    except Exception as error:  # noqa: BLE001 - parameter boundary
        return ParameterUpdate(
            SetParametersResult(successful=False, reason=error_text(error))
        )
    return ParameterUpdate(SetParametersResult(successful=True), updated)


__all__ = [
    "PARAMETER_DEFAULTS",
    "ParameterUpdate",
    "declare_driver_parameters",
    "prepare_parameter_update",
]
