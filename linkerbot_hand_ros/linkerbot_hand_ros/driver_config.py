"""Validated, zero-I/O configuration for the Hand SDK ROS driver."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, fields, replace

from linkerbot_hand import (
    AngleFeedbackPolicy,
    DeviceConfig,
    HandSide,
    PollingPlan,
    ProtocolKind,
    TelemetrySemantic,
    TransportKind,
    ValidationError,
)
from linkerbot_hand.capabilities.polling import resolve_poll_rates
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand.capabilities.types import DeviceCapabilities

from .transport_config import TransportConfiguration, parse_transport_configuration

POLL_RATE_PARAMETERS: Mapping[str, TelemetrySemantic] = {
    "angles_hz": TelemetrySemantic.ANGLES,
    "speeds_hz": TelemetrySemantic.MEASURED_SPEEDS,
    "force_hz": TelemetrySemantic.FORCE,
    "force_fn_hz": TelemetrySemantic.FORCE,
    "force_fns_hz": TelemetrySemantic.FORCE_FNS,
    "force_ft_hz": TelemetrySemantic.FORCE_FT,
    "force_fts_hz": TelemetrySemantic.FORCE_FTS,
    "force_fd_hz": TelemetrySemantic.FORCE_FD,
    "force_fds_hz": TelemetrySemantic.FORCE_FDS,
    "force_px_hz": TelemetrySemantic.FORCE_PX,
    "force_xyz_hz": TelemetrySemantic.FORCE,
    "force_xs_hz": TelemetrySemantic.FORCE,
    "force_ys_hz": TelemetrySemantic.FORCE,
    "force_zs_hz": TelemetrySemantic.FORCE,
    "force_t_hz": TelemetrySemantic.FORCE,
    "force_x_hz": TelemetrySemantic.FORCE,
    "force_y_hz": TelemetrySemantic.FORCE,
    "force_z_hz": TelemetrySemantic.FORCE,
    "temperature_hz": TelemetrySemantic.TEMPERATURES,
    "current_hz": TelemetrySemantic.CURRENTS,
    "faults_hz": TelemetrySemantic.FAULTS,
    "torques_hz": TelemetrySemantic.TORQUES,
    "voltage_hz": TelemetrySemantic.VOLTAGES,
}
DEVICE_CONFIG_PARAMETERS = frozenset(
    {
        "command_rate_hz",
        "modbus_slave_id",
        "modbus_matrix_rows",
        "modbus_matrix_columns",
        "discrete_queue_capacity",
        "mailbox_capacity",
        "route_queue_capacity",
        "identity_timeout_s",
        "transaction_timeout_s",
        "shutdown_timeout_s",
        "auto_reconnect",
        "reconnect_initial_delay_s",
        "reconnect_max_delay_s",
        "recovery_max_attempts",
        "recovery_timeout_s",
        "recovery_retry_delay_s",
    }
)
RUNTIME_RATE_PARAMETERS = frozenset(
    (
        *POLL_RATE_PARAMETERS,
        "angle_feedback",
        "publish_rate_hz",
        "diagnostic_rate_hz",
    )
)
IDENTITY_PARAMETERS = frozenset(
    {
        "model",
        "side",
        "transport_json",
        "protocol",
        "hop_transport",
        "hop_request_id",
        "hop_brs",
    }
)
STATIC_PARAMETERS = (
    IDENTITY_PARAMETERS | DEVICE_CONFIG_PARAMETERS | {"publish_joint_states"}
)
DRIVER_PARAMETERS = frozenset(
    (
        *STATIC_PARAMETERS,
        *RUNTIME_RATE_PARAMETERS,
        "publish_command_history",
        "diagnostics_verbose",
    )
)

ParameterReader = Callable[[str], object]


@dataclass(frozen=True, slots=True)
class DriverConfiguration:
    """One immutable parameter snapshot captured during configure."""

    declared_capabilities: DeviceCapabilities
    transport: TransportConfiguration | None
    device_config: DeviceConfig
    polling_plan: PollingPlan
    publish_rate_hz: float
    diagnostic_rate_hz: float
    auto_detect_l30: bool = False

    @property
    def model(self) -> str:
        return self.declared_capabilities.model

    @property
    def side(self) -> str | None:
        side = self.declared_capabilities.side
        return None if side is HandSide.NOT_APPLICABLE else side.value

    def with_runtime_rates(
        self,
        updates: Mapping[str, object],
    ) -> DriverConfiguration:
        """Return a validated copy containing only rate parameter changes."""

        unknown = set(updates).difference(RUNTIME_RATE_PARAMETERS)
        if unknown:
            names = ", ".join(sorted(unknown))
            raise ValidationError(
                f"parameters are not runtime-adjustable rates: {names}"
            )

        plan_values = {
            item.name: getattr(self.polling_plan, item.name)
            for item in fields(PollingPlan)
        }
        for name in POLL_RATE_PARAMETERS:
            if name in updates:
                plan_values[name] = _finite_rate(name, updates[name], allow_zero=True)
        if "angle_feedback" in updates:
            plan_values["angle_feedback"] = _angle_feedback_policy(
                updates["angle_feedback"]
            )
        plan = PollingPlan(**plan_values)
        validate_polling_plan(self.declared_capabilities, plan)

        publish_rate_hz = self.publish_rate_hz
        if "publish_rate_hz" in updates:
            publish_rate_hz = _finite_rate(
                "publish_rate_hz", updates["publish_rate_hz"], allow_zero=True
            )
        diagnostic_rate_hz = self.diagnostic_rate_hz
        if "diagnostic_rate_hz" in updates:
            diagnostic_rate_hz = _finite_rate(
                "diagnostic_rate_hz",
                updates["diagnostic_rate_hz"],
                allow_zero=True,
            )
        return replace(
            self,
            polling_plan=plan,
            publish_rate_hz=publish_rate_hz,
            diagnostic_rate_hz=diagnostic_rate_hz,
        )


def read_driver_configuration(
    read_parameter: ParameterReader,
    *,
    discovered_capabilities: DeviceCapabilities | None = None,
) -> DriverConfiguration:
    """Read all final driver parameters without opening or querying a device."""

    model_value = read_parameter("model")
    if not isinstance(model_value, str) or not model_value.strip():
        raise ValidationError("model must be a non-empty string")
    model = model_value.strip()
    side_value = read_parameter("side")
    if not isinstance(side_value, str):
        raise ValidationError("side must be a string")
    side = side_value.strip() or None
    protocol = read_parameter("protocol")
    wire = read_parameter("hop_transport")
    request_id = read_parameter("hop_request_id")
    brs = read_parameter("hop_brs")
    if not isinstance(protocol, str) or protocol not in (
        "",
        "legacy",
        "hop",
        "modbus_rtu",
        "l30_z",
    ):
        raise ValidationError(
            "protocol must be empty, legacy, hop, modbus_rtu or l30_z"
        )
    if not isinstance(wire, str) or wire not in ("", "can", "can_fd"):
        raise ValidationError("hop_transport must be empty, can or can_fd")
    if type(request_id) is not int or not -1 <= request_id <= 0x3FE:
        raise ValidationError("hop_request_id must be -1 or within 0..0x3FE")
    if type(brs) is not bool:
        raise ValidationError("hop_brs must be bool")
    capabilities = get_declared_capabilities(
        model,
        side=side,
        protocol=protocol
        or (discovered_capabilities.protocol if discovered_capabilities else None),
    )
    hop = capabilities.protocol is ProtocolKind.HOP
    if (
        capabilities.model == "A30"
        and discovered_capabilities is None
        and request_id == -1
    ):
        raise ValidationError("A30 requires an explicit hop_request_id (0..0x3FE)")
    if not hop and (wire or request_id != -1 or brs):
        raise ValidationError("HOP parameters require protocol=hop")
    hop_transport = TransportKind(
        wire
        or (
            discovered_capabilities.transport.kind.value
            if hop and discovered_capabilities
            else "can_fd"
        )
    )
    if hop:
        capabilities = get_declared_capabilities(
            model,
            side=side,
            protocol=capabilities.protocol,
            transport_kind=hop_transport,
        )

    if discovered_capabilities is None:
        transport = parse_transport_configuration(read_parameter("transport_json"))
    else:
        if (capabilities.model, capabilities.side) != (
            discovered_capabilities.model,
            discovered_capabilities.side,
        ):
            raise ValidationError("model/side disagree with the discovery binding")
        if (capabilities.protocol, capabilities.transport.kind) != (
            discovered_capabilities.protocol,
            discovered_capabilities.transport.kind,
        ):
            raise ValidationError(
                "protocol/transport disagree with the discovery binding"
            )
        if read_parameter("transport_json") != "":
            raise ValidationError("discovery bindings cannot use manual transport_json")
        # The SDK candidate owns the complete transport recipe and endpoint.
        transport = None
        capabilities = discovered_capabilities
    transaction_timeout_s = _finite_rate(
        "transaction_timeout_s",
        read_parameter("transaction_timeout_s"),
        allow_zero=True,
    )
    matrix_rows = read_parameter("modbus_matrix_rows")
    matrix_columns = read_parameter("modbus_matrix_columns")
    if any(
        type(v) is not int or not 0 <= v <= 15 for v in (matrix_rows, matrix_columns)
    ):
        raise ValidationError("Modbus matrix dimensions must be integers within 0..15")
    if bool(matrix_rows) != bool(matrix_columns):
        raise ValidationError("Modbus matrix dimensions must both be zero or positive")
    command_rate = _finite_rate(
        "command_rate_hz", read_parameter("command_rate_hz"), allow_zero=True
    )
    if command_rate == 0:
        # Resolve after discovery so an explicit positive limit always wins.
        high_rate = (
            capabilities.model == "O30" and hop_transport is TransportKind.CAN_FD
        )
        command_rate = 2000.0 if high_rate else 250.0
    device_config = DeviceConfig(
        modbus_slave_id=read_parameter("modbus_slave_id"),
        modbus_matrix_size=(matrix_rows, matrix_columns) if matrix_rows else None,
        hop_request_id=None if request_id == -1 else request_id,
        hop_brs=brs,
        hop_transport=hop_transport,
        command_rate_hz=command_rate,
        discrete_queue_capacity=read_parameter("discrete_queue_capacity"),
        mailbox_capacity=read_parameter("mailbox_capacity"),
        route_queue_capacity=read_parameter("route_queue_capacity"),
        identity_timeout_s=read_parameter("identity_timeout_s"),
        # ROS numeric parameters cannot represent SDK None; zero selects the
        # protocol's own response window, positive values explicitly override it.
        transaction_timeout_s=(
            None if transaction_timeout_s == 0 else transaction_timeout_s
        ),
        shutdown_timeout_s=read_parameter("shutdown_timeout_s"),
        auto_reconnect=read_parameter("auto_reconnect"),
        reconnect_initial_delay_s=read_parameter("reconnect_initial_delay_s"),
        reconnect_max_delay_s=read_parameter("reconnect_max_delay_s"),
        recovery_max_attempts=read_parameter("recovery_max_attempts"),
        recovery_timeout_s=read_parameter("recovery_timeout_s"),
        recovery_retry_delay_s=read_parameter("recovery_retry_delay_s"),
    )
    if capabilities.protocol is not ProtocolKind.MODBUS_RTU and (
        device_config.modbus_slave_id != 1
        or device_config.modbus_matrix_size is not None
    ):
        raise ValidationError("Modbus parameters require protocol=modbus_rtu")
    if (
        capabilities.protocol is ProtocolKind.MODBUS_RTU
        and capabilities.model != "L20"
        and matrix_rows
    ):
        raise ValidationError("only L20 supports configuring Modbus matrix dimensions")
    plan = PollingPlan(
        **{
            name: _finite_rate(name, read_parameter(name), allow_zero=True)
            for name in POLL_RATE_PARAMETERS
        },
        angle_feedback=_angle_feedback_policy(read_parameter("angle_feedback")),
    )
    validate_polling_plan(capabilities, plan)
    return DriverConfiguration(
        declared_capabilities=capabilities,
        auto_detect_l30=(
            capabilities.model == "L30"
            and not protocol
            and discovered_capabilities is None
        ),
        transport=transport,
        device_config=device_config,
        polling_plan=plan,
        publish_rate_hz=_finite_rate(
            "publish_rate_hz",
            read_parameter("publish_rate_hz"),
            allow_zero=True,
        ),
        diagnostic_rate_hz=_finite_rate(
            "diagnostic_rate_hz",
            read_parameter("diagnostic_rate_hz"),
            allow_zero=True,
        ),
    )


def validate_polling_plan(
    capabilities: DeviceCapabilities,
    plan: PollingPlan,
) -> None:
    """Reject requested query channels not declared by the selected profile."""

    if not isinstance(capabilities, DeviceCapabilities):
        raise ValidationError("capabilities must be DeviceCapabilities")
    if not isinstance(plan, PollingPlan):
        raise ValidationError("plan must be PollingPlan")
    # Keep default-field fallback, descriptor discovery and shared-query
    # validation identical to HandDevice.start_polling().
    resolve_poll_rates(plan, capabilities)


def _finite_rate(name: str, value: object, *, allow_zero: bool) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or value < 0
        or (not allow_zero and value == 0)
    ):
        qualifier = "non-negative" if allow_zero else "positive"
        raise ValidationError(f"{name} must be finite and {qualifier}")
    return float(value)


def _angle_feedback_policy(value: object) -> AngleFeedbackPolicy:
    if not isinstance(value, str) or not value.strip():
        raise ValidationError("angle_feedback must be a non-empty string")
    try:
        return AngleFeedbackPolicy(value.strip().lower())
    except ValueError as error:
        choices = ", ".join(policy.value for policy in AngleFeedbackPolicy)
        raise ValidationError(f"angle_feedback must be one of: {choices}") from error


__all__ = [
    "DEVICE_CONFIG_PARAMETERS",
    "DRIVER_PARAMETERS",
    "IDENTITY_PARAMETERS",
    "POLL_RATE_PARAMETERS",
    "RUNTIME_RATE_PARAMETERS",
    "STATIC_PARAMETERS",
    "DriverConfiguration",
    "read_driver_configuration",
    "validate_polling_plan",
]
