"""Reliable low-frequency ROS management services for one hand device."""

# Service boundaries must translate every SDK/backend exception to stable fields.
# ruff: noqa: BLE001

from __future__ import annotations

import math
import time
from collections.abc import Callable
from contextlib import nullcontext
from typing import Any

from linkerbot_hand import (
    CommandSemantic,
    DeviceNotReadyError,
    ErrorCode,
    HandDevice,
    HandError,
    HandSnapshot,
    ReadMode,
    TelemetrySemantic,
    TimeoutError,
    UnsupportedOperationError,
    ValidationError,
)
from linkerbot_hand.capabilities.types import DeviceCapabilities
from rclpy.callback_groups import CallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.lifecycle import LifecycleNode

from linkerbot_hand_msgs import srv as ros_services
from linkerbot_hand_msgs.msg import HandRawCommand
from linkerbot_hand_msgs.srv import (
    GetDeviceInfo,
    GetRawValues,
    GetSensorInfo,
    GetStallProtection,
    Recover,
    SetRawValues,
    SubmitCommand,
)

from .admin_worker import AdminWorker
from .callback_gate import CallbackGate
from .command_router import (
    DiscreteOperation,
    RoutedCommand,
    route_discrete_operation,
    route_force_set_angles,
    route_raw_command,
)
from .conversion import (
    device_info_to_message,
    stall_protection_to_message,
    state_telemetry_to_message,
)
from .conversion.sensor_info import sensor_info_to_messages

_STALL_SETTERS = {
    "stall_detection_times": CommandSemantic.STALL_DETECTION_TIMES,
    "stall_thresholds": CommandSemantic.STALL_THRESHOLDS,
    "stall_hold_currents": CommandSemantic.STALL_HOLD_CURRENTS,
}
_CONFIG_SETTERS = {
    "accelerations": CommandSemantic.ACCELERATIONS,
    "motion_times": CommandSemantic.MOTION_TIMES,
    **_STALL_SETTERS,
    "stall_hold_torques": CommandSemantic.STALL_HOLD_TORQUES,
    "limit_compensations": CommandSemantic.LIMIT_COMPENSATIONS,
    "position_kp": CommandSemantic.POSITION_KP,
    "position_kd": CommandSemantic.POSITION_KD,
    "torque_kd": CommandSemantic.TORQUE_KD,
}
_RAW_GETTERS = {
    TelemetrySemantic.ANGLES: "get_angles",
    TelemetrySemantic.CONFIGURED_ANGLES: "get_configured_angles",
    TelemetrySemantic.CONFIGURED_TORQUES: "get_configured_torques",
    TelemetrySemantic.STALL_HOLD_TORQUES: "get_stall_hold_torques",
    TelemetrySemantic.STALL_DETECTION_TIMES: "get_stall_detection_times",
    TelemetrySemantic.STALL_THRESHOLDS: "get_stall_thresholds",
    TelemetrySemantic.CONFIGURED_SPEEDS: "get_configured_speeds",
    TelemetrySemantic.CONFIGURED_ACCELERATIONS: "get_configured_accelerations",
    TelemetrySemantic.CURRENT_LIMITS: "get_current_limits",
    TelemetrySemantic.TORQUES_LIMITS: "get_torques_limits",
    TelemetrySemantic.MOTION_TIMES: "get_motion_times",
    TelemetrySemantic.LIMIT_COMPENSATIONS: "get_limit_compensations",
    TelemetrySemantic.POSITION_KP: "get_position_kp",
    TelemetrySemantic.POSITION_KD: "get_position_kd",
    TelemetrySemantic.TORQUE_KD: "get_torque_kd",
}

# These optional SDK channels use the existing low-frequency raw services.
for _name in ("voltage_limits", "temperature_limits"):
    if (_command := CommandSemantic.__members__.get(_name.upper())) is not None:
        _CONFIG_SETTERS[_name] = _command
    if (_telemetry := TelemetrySemantic.__members__.get(_name.upper())) is not None:
        _RAW_GETTERS[_telemetry] = f"get_{_name}"


class ManagementInterface:
    """Own bounded admin execution and reliable service endpoints."""

    def __init__(
        self,
        node: LifecycleNode,
        *,
        capabilities: DeviceCapabilities,
        device: Callable[[], HandDevice],
        is_active: Callable[[], bool],
        track: Callable[[RoutedCommand, float | None], None],
        shutdown_timeout_s: float,
        worker_capacity: int,
        gate: CallbackGate,
    ) -> None:
        if not isinstance(capabilities, DeviceCapabilities):
            raise TypeError("capabilities must be DeviceCapabilities")
        if not isinstance(gate, CallbackGate):
            raise TypeError("gate must be CallbackGate")
        self._node = node
        self._capabilities = capabilities
        self._device = device
        self._is_active = is_active
        self._track = track
        self._shutdown_timeout_s = shutdown_timeout_s
        self._gate = gate
        self._test_admission = CallbackGate(name=f"{node.get_name()}-management-test")
        self._worker = AdminWorker(
            capacity=worker_capacity,
            name=f"{node.get_name()}-admin",
        )
        self._callback_group = MutuallyExclusiveCallbackGroup()
        self._services: list[Any] = []
        self._services_ready = False

    def create(self, capabilities: DeviceCapabilities | None = None) -> None:
        """Allocate services after the driver has retained this cleanup owner."""

        if self._services_ready:
            # Deactivation retains services and the device lease. Never admit
            # commands for a different dialect on reactivation.
            if (
                capabilities is not None
                and self._capabilities.protocol != capabilities.protocol
            ):
                raise ValidationError("L30 protocol changed; clean up and reconfigure")
            return
        if self._services:
            # A registration failure can also fail to unwind. Retry cleanup
            # before replacing the services; a partial set is never usable.
            self.destroy()
        if capabilities is not None:
            self._capabilities = capabilities
        try:
            self._create_services()
        except Exception:
            self.destroy()
            raise
        self._services_ready = True

    def activate(self) -> None:
        """Enable bounded active-read work for the lifecycle active state."""

        self._worker.start()

    def deactivate(self) -> None:
        """Stop the worker before the SDK connection can be closed."""

        self._worker.stop(timeout_s=self._shutdown_timeout_s)

    def destroy(self) -> None:
        """Stop work and destroy every service entity."""

        self._services_ready = False
        self.deactivate()
        while self._services:
            self._node.destroy_service(self._services[-1])
            self._services.pop()

    @property
    def worker_active(self) -> bool:
        return self._worker.active

    def _create_services(self) -> None:
        operations = self._capabilities.operations
        if operations.read_device_info:
            self._add_service(
                GetDeviceInfo,
                "~/get_device_info",
                self._get_device_info,
            )
        if any(
            field.query_channel is not None for field in self._capabilities.force_fields
        ):
            self._add_service(GetSensorInfo, "~/get_sensor_info", self._get_sensor_info)
        if operations.read_stall_protection:
            self._add_service(
                GetStallProtection,
                "~/get_stall_protection",
                self._get_stall_protection,
            )
        self._add_service(
            Recover,
            "~/recover",
            self._recover,
        )
        if operations.write_stall_protection:
            for name, semantic in _STALL_SETTERS.items():
                if self._capabilities.command(semantic) is None:
                    continue
                self._add_service(
                    SetRawValues,
                    f"~/set_{name}",
                    lambda request, response, value=name: self._set_raw_values(
                        value,
                        request,
                        response,
                    ),
                    callback_group=self._node.default_callback_group,
                )
        for name, semantic in _CONFIG_SETTERS.items():
            if name in _STALL_SETTERS or self._capabilities.command(semantic) is None:
                continue
            self._add_service(
                SetRawValues,
                f"~/set_{name}",
                lambda request, response, value=name: self._set_raw_values(
                    value, request, response
                ),
                callback_group=self._node.default_callback_group,
            )
        for semantic, getter in _RAW_GETTERS.items():
            if self._capabilities.telemetry_channel(semantic) is None:
                continue
            self._add_service(
                GetRawValues,
                f"~/{getter}",
                lambda request, response, value=semantic: self._get_raw_values(
                    value, request, response
                ),
            )
        if getattr(operations, "force_set_angles", False) and hasattr(
            ros_services, "ForceSetAngles"
        ):
            self._add_service(
                ros_services.ForceSetAngles,
                "~/force_set_angles",
                self._force_set_angles,
                callback_group=self._node.default_callback_group,
            )
        for operation in DiscreteOperation:
            if not getattr(operations, operation.value):
                continue
            self._add_service(
                SubmitCommand,
                f"~/{operation.value}",
                lambda request, response, value=operation: self._submit_discrete(
                    value,
                    request,
                    response,
                ),
                callback_group=self._node.default_callback_group,
            )

    def _add_service(
        self,
        service_type: Any,
        name: str,
        callback: Any,
        *,
        callback_group: CallbackGroup | None = None,
    ) -> None:
        def guarded(request, response):
            # The test switch refuses to start while a callback is admitted.
            # Do not hold the parameter lock while a slow SDK read completes.
            with self._test_admission.admit():
                return callback(request, response)

        # Command services only submit and track an SDK handle. Keep these short
        # callbacks in the lifecycle/control group so deactivate cannot overtake
        # submission; blocking reads and recovery retain their independent group.
        service = self._node.create_service(
            service_type,
            name,
            guarded,
            callback_group=(
                self._callback_group if callback_group is None else callback_group
            ),
        )
        self._services.append(service)

    @property
    def busy(self) -> bool:
        return self._test_admission.in_flight > 0

    def _get_device_info(
        self,
        request: GetDeviceInfo.Request,
        response: GetDeviceInfo.Response,
    ) -> GetDeviceInfo.Response:
        with self._gate.admit() as admitted:
            if not self._require_ready(admitted, response):
                return response
            try:
                timeout = self._request_timeout(request.timeout_s)
                info, _ = self._worker.call(
                    "get_device_info",
                    lambda: self._read_in_generation(
                        lambda: self._device().get_device_info(timeout)
                    ),
                    timeout_s=_worker_timeout(timeout),
                )
                response.success = True
                response.info = device_info_to_message(info)
                response.message = "device information refreshed"
            except Exception as error:
                _set_failure(response, error)
            return response

    def _get_sensor_info(self, request, response):
        with self._gate.admit() as admitted:
            if not self._require_ready(admitted, response):
                return response
            try:
                timeout = self._request_timeout(request.timeout_s)
                info, _ = self._worker.call(
                    "get_sensor_info",
                    lambda: self._read_in_generation(
                        lambda: self._device().get_sensor_info(timeout=timeout)
                    ),
                    timeout_s=_worker_timeout(timeout),
                )
                response.sensors = sensor_info_to_messages(info)
                response.success = True
                response.message = "sensor information available"
            except Exception as error:
                _set_failure(response, error)
            return response

    def _get_stall_protection(
        self,
        request: GetStallProtection.Request,
        response: GetStallProtection.Response,
    ) -> GetStallProtection.Response:
        with self._gate.admit() as admitted:
            if not self._require_ready(admitted, response):
                return response
            try:
                timeout = self._request_timeout(request.timeout_s)
                snapshot, generation = self._worker.call(
                    "get_stall_protection",
                    lambda: self._read_in_generation(
                        lambda: self._read_stall_protection(timeout)
                    ),
                    timeout_s=_worker_timeout(timeout),
                )
                message = stall_protection_to_message(
                    snapshot,
                    self._device()._get_profile(),
                    connection_generation=generation,
                )
                if message is None:
                    raise RuntimeError("stall protection cache is unavailable")
                response.detection_times = message.detection_times
                response.detection_times_unit = message.detection_times_unit
                response.thresholds = message.thresholds
                response.thresholds_unit = message.thresholds_unit
                response.hold_currents = message.hold_currents
                response.hold_currents_unit = message.hold_currents_unit
                response.header = message.header
                response.success = True
                response.message = "stall protection refreshed"
            except Exception as error:
                _set_failure(response, error)
            return response

    def _read_in_generation(self, read):
        """Bind service metadata to its actual session, never publisher lag."""
        generation = self._device().get_health().connection_generation
        result = read()
        if self._device().get_health().connection_generation != generation:
            raise DeviceNotReadyError("connection changed during service read")
        return result, generation

    def _get_raw_values(
        self,
        semantic: TelemetrySemantic,
        request: GetRawValues.Request,
        response: GetRawValues.Response,
    ) -> GetRawValues.Response:
        with self._gate.admit() as admitted:
            if not self._require_ready(admitted, response):
                return response
            try:
                timeout = self._request_timeout(request.timeout_s)
                device = self._device()
                capability = device._get_profile().telemetry_channel(semantic)
                if capability is None:
                    raise UnsupportedOperationError(f"{semantic.value} is unsupported")
                getter_name = _RAW_GETTERS[semantic]
                getter = getattr(device, getter_name)
                # The SDK getter owns query/cache and firmware support semantics.
                # Never emulate a query by writing a target or refreshing a stamp.
                sample, _generation = self._worker.call(
                    getter_name,
                    lambda: self._read_in_generation(lambda: getter(timeout)),
                    timeout_s=_worker_timeout(timeout),
                )
                message = state_telemetry_to_message(sample, capability)
                response.raw = message.raw
                response.unit = message.unit
                response.header = message.header
                response.success = True
                if capability.read_mode is ReadMode.COMMAND_CACHE:
                    response.message = "local command cache; no device query performed"
                elif capability.read_mode is ReadMode.COMMAND_RESPONSE:
                    response.message = (
                        "last device command response; no device query performed"
                    )
                else:
                    response.message = f"{semantic.value} refreshed from device"
            except Exception as error:
                _set_failure(response, error)
            return response

    def _recover(
        self,
        request: Recover.Request,
        response: Recover.Response,
    ) -> Recover.Response:
        with self._gate.admit() as admitted:
            if not self._require_ready(admitted, response):
                return response
            try:
                timeout = self._request_timeout(request.timeout_s)
                self._worker.call(
                    "recover",
                    lambda: self._device().recover(timeout),
                    timeout_s=_worker_timeout(timeout),
                )
                response.success = True
                response.message = "identity-verified recovery completed"
            except Exception as error:
                _set_failure(response, error)
            return response

    def _set_raw_values(
        self,
        name: str,
        request: SetRawValues.Request,
        response: SetRawValues.Response,
    ) -> SetRawValues.Response:
        return self._submit_command(
            lambda: route_raw_command(
                self._device(),
                _CONFIG_SETTERS[name],
                HandRawCommand(user_sequence=request.user_sequence, raw=request.raw),
                require_client_id=False,
            ),
            response,
        )

    def _force_set_angles(
        self,
        request: ros_services.ForceSetAngles.Request,
        response: ros_services.ForceSetAngles.Response,
    ) -> ros_services.ForceSetAngles.Response:
        return self._submit_command(
            lambda: route_force_set_angles(self._device(), request), response
        )

    def _submit_discrete(
        self,
        operation: DiscreteOperation,
        _request: SubmitCommand.Request,
        response: SubmitCommand.Response,
    ) -> SubmitCommand.Response:
        return self._submit_command(
            lambda: route_discrete_operation(self._device(), operation), response
        )

    def _submit_command(
        self, submit: Callable[[], RoutedCommand], response: Any
    ) -> Any:
        driver_received_at = time.monotonic()
        with self._gate.admit() as admitted:
            if not self._require_ready(admitted, response, accepted_field=True):
                return response
            try:
                routed = submit()
                self._track(routed, driver_received_at)
                response.accepted = True
                response.command_id = routed.handle.command_id
                response.message = "command accepted; delivery is asynchronous"
            except Exception as error:
                _set_failure(response, error, accepted_field=True)
            return response

    def _read_stall_protection(self, timeout_s: float) -> HandSnapshot:
        deadline = time.monotonic() + timeout_s
        device = self._device()
        for semantic, getter in (
            (TelemetrySemantic.STALL_DETECTION_TIMES, device.get_stall_detection_times),
            (TelemetrySemantic.STALL_THRESHOLDS, device.get_stall_thresholds),
            (TelemetrySemantic.STALL_HOLD_CURRENTS, device.get_stall_hold_currents),
        ):
            if self._capabilities.telemetry_channel(semantic) is None:
                continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    "stall protection read exceeded its overall deadline",
                    operation="get_stall_protection",
                )
            getter(remaining)
        return device.get_snapshot()

    def _request_timeout(self, value: object) -> float:
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValidationError("timeout_s must be finite and positive")
        timeout = float(value)
        if _worker_timeout(timeout) >= self._shutdown_timeout_s:
            raise ValidationError(
                "service timeout must leave time for bounded lifecycle shutdown"
            )
        return timeout

    def _require_ready(
        self,
        admitted: bool,
        response: Any,
        *,
        accepted_field: bool = False,
    ) -> bool:
        """Reject work the gate refused or the lifecycle no longer accepts."""

        lock = getattr(self._node, "_parameter_lock", None)
        with lock if lock is not None else nullcontext():
            ready = admitted and self._is_active()
        if ready:
            return True
        if accepted_field:
            response.accepted = False
        else:
            response.success = False
        response.error_code = ErrorCode.DEVICE_NOT_READY.value
        response.message = "lifecycle node is not active"
        return False


def _worker_timeout(device_timeout_s: float) -> float:
    return device_timeout_s + max(0.05, device_timeout_s * 0.1)


def _set_failure(
    response: Any,
    error: BaseException,
    *,
    accepted_field: bool = False,
) -> None:
    if accepted_field:
        response.accepted = False
    else:
        response.success = False
    response.error_code = (
        error.code.value if isinstance(error, HandError) else ErrorCode.INTERNAL.value
    )
    response.message = str(error)


__all__ = ["ManagementInterface"]
