"""ROS entity ownership and zero-I/O publication for one configured driver."""

# ROS callback boundaries report arbitrary SDK/backend exceptions.
# ruff: noqa: BLE001

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from diagnostic_msgs.msg import DiagnosticArray, KeyValue
from linkerbot_hand import AngleFeedbackPolicy, HandDevice, HandSnapshot, LifecycleError
from linkerbot_hand.capabilities.types import DeviceCapabilities
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.lifecycle import LifecycleNode

from .cache_change_worker import CacheChangeWorker
from .callback_gate import CallbackGate
from .command_interface import CommandInterface
from .diagnostics import build_diagnostic_status, build_fault_diagnostics
from .driver_config import DriverConfiguration
from .management import ManagementInterface
from .metrics import DriverMetrics
from .periodic_worker import PeriodicCallbackWorker
from .qos import HIGH_RATE_PUBLISHER_EVENTS, STATE_QOS
from .state_publisher import SnapshotPublisher

_COMMAND_STATUS_RATE_HZ = 100.0


class DriverInterfaces:
    """Own every ROS entity created during the configured lifecycle state."""

    def __init__(
        self,
        node: LifecycleNode,
        configuration: DriverConfiguration,
        *,
        device: Callable[[], HandDevice],
        is_active: Callable[[], bool],
        error_text: Callable[[BaseException], str],
    ) -> None:
        self._node = node
        self._configuration = configuration
        self._device = device
        self._is_active = is_active
        self._error_text = error_text
        self._metrics = DriverMetrics()
        self._diagnostic_callback_group = MutuallyExclusiveCallbackGroup()
        # Callbacks outside the lifecycle control group run concurrently with
        # lifecycle transitions, so they must be drained before destruction.
        self._gate = CallbackGate(name=f"{node.get_name()}-callbacks")
        self.snapshot: SnapshotPublisher | None = None
        self.commands: CommandInterface | None = None
        self.management: ManagementInterface | None = None
        self.diagnostic_publisher: Any | None = None
        self._last_snapshot: HandSnapshot | None = None
        self._state_worker = CacheChangeWorker(
            self.wait_and_publish_cached_state,
            self.publish_cached_state,
            name=f"{node.get_name()}-state-publisher",
        )
        self._status_worker = PeriodicCallbackWorker(
            self.publish_command_status,
            name=f"{node.get_name()}-command-status",
        )
        self.description_timer: Any | None = None
        self.diagnostic_timer: Any | None = None

    def create(self) -> None:
        """Allocate entities after the node has retained this cleanup owner."""

        self._create()

    def bind_l30(self, configuration: DriverConfiguration) -> None:
        """Bind services and diagnostics only after a manual L30 identifies itself."""

        self._require_management().create(configuration.declared_capabilities)
        self._configuration = configuration

    def suspend_for_can_change(self) -> None:
        """Drain all readers before changing the underlying SDK connection."""
        self._gate.close(self._configuration.device_config.shutdown_timeout_s)
        self.deactivate()

    def activate(self, capabilities: DeviceCapabilities, *, configuration=None) -> None:
        """Enable admin work, command subscriptions, and cached publication."""

        if configuration is not None:
            self._configuration = configuration
        self._require_management().activate()
        self._require_commands().activate(capabilities)
        self._require_snapshot().reset()
        self._last_snapshot = None
        device = self._device()
        generation = device.get_snapshot().connection_generation
        current = self._profile_for_generation(device, generation)
        if current is not None:
            self._require_snapshot().publish_description(
                current, connection_generation=generation
            )
        self.apply_rates(self._configuration)
        self.publish_cached_state()
        self._state_worker.start(self._configuration.publish_rate_hz)
        self._status_worker.start(_COMMAND_STATUS_RATE_HZ)
        if not self._gate.open:
            self._gate.reopen()

    def deactivate(self) -> None:
        """Disable active entities and stop the bounded admin worker."""

        errors: list[BaseException] = []
        try:
            self.cancel_active_timers()
        except BaseException as error:
            errors.append(error)
        if self.commands is not None:
            try:
                self.commands.deactivate()
            except BaseException as error:
                errors.append(error)
        if self.management is not None:
            try:
                self.management.deactivate()
            except BaseException as error:
                errors.append(error)
        if errors:
            raise LifecycleError(
                "one or more active ROS interfaces did not stop cleanly",
                operation="deactivate_ros_interfaces",
                cause=errors[0],
            )

    def apply_rates(self, configuration: DriverConfiguration) -> None:
        """Apply validated ROS timer rates and retain the new snapshot."""

        self._configuration = configuration
        self._state_worker.set_rate(configuration.publish_rate_hz)
        self._status_worker.set_rate(
            _COMMAND_STATUS_RATE_HZ if self._is_active() else 0.0
        )
        self._set_timer_rate(
            self.diagnostic_timer,
            configuration.diagnostic_rate_hz,
            enabled=True,
        )
        self._set_timer_rate(
            self.description_timer,
            10.0,
            enabled=self._is_active(),
        )

    def publish_description(self, capabilities: DeviceCapabilities) -> None:
        self._require_snapshot().publish_description(capabilities)

    def publish_cached_state(self) -> None:
        """Read only immutable SDK memory and publish changed sample signatures."""

        if not self._is_active():
            return
        try:
            device = self._device()
            snapshot = device.get_snapshot()
            self._publish_snapshot(snapshot)
            self._last_snapshot = snapshot
        except Exception as error:
            self._record_state_error(error)

    def wait_and_publish_cached_state(self, timeout_s: float) -> bool:
        """Publish one cache revision immediately and report whether it changed."""

        if not self._is_active():
            return False
        try:
            device = self._device()
            previous = self._last_snapshot
            if previous is None:
                previous = device.get_snapshot()
            snapshot = device.wait_for_snapshot(
                previous,
                timeout_s,
                wake_on_command_feedback=(
                    self._configuration.polling_plan.angle_feedback
                    is not AngleFeedbackPolicy.QUERY_ONLY
                ),
            )
            if not self._is_active():
                return False
            changed = _snapshot_revision(snapshot) != _snapshot_revision(previous)
            if not changed:
                return False
            self._publish_snapshot(snapshot)
            self._last_snapshot = snapshot
            return True
        except Exception as error:
            self._record_state_error(error)
            return False

    def _publish_snapshot(
        self,
        snapshot: HandSnapshot,
    ) -> None:
        capabilities = self._profile_for_generation(
            self._device(), snapshot.connection_generation
        )
        if capabilities is None or not self._node.context.ok():
            return
        source = getattr(snapshot.angles, "_source", None)
        publications = self._require_snapshot().publish_snapshot(
            snapshot,
            angle_feedback_policy=self._configuration.polling_plan.angle_feedback,
            angle_origin=source.meta.origin if source is not None else None,
            capabilities=capabilities,
            clock_revision=getattr(
                getattr(self._node, "_collection_clock", None), "revision", 0
            ),
        )
        if publications:
            self._metrics.record_state_success()

    @staticmethod
    def _profile_for_generation(
        device: HandDevice, generation: int
    ) -> DeviceCapabilities | None:
        current = getattr(device, "_profile_for_generation", None)
        if current is not None:
            return current(generation)
        capabilities = device._get_profile()
        if device.get_snapshot().connection_generation != generation:
            return None
        return capabilities

    def _record_state_error(self, error: Exception) -> None:
        if self._node.context.ok():
            self._metrics.record_state_error(error)
            self._report_publication_error("cached state", error)

    def _report_publication_error(self, name: str, error: Exception) -> None:
        # SIGINT can invalidate the context between the last check and publish(),
        # before the lifecycle owner has a chance to drain its workers.
        if not self._node.context.ok():
            return
        self._node.get_logger().error(
            f"{name} publication failed: {self._error_text(error)}",
            throttle_duration_sec=5.0,
        )

    def publish_runtime_description(self) -> None:
        """Publish capability changes and identify descriptor sensors once per connection."""

        with self._gate.admit() as admitted:
            if not admitted or not self._is_active():
                return
            try:
                device = self._device()
                generation = device.get_snapshot().connection_generation
                capabilities = self._profile_for_generation(device, generation)
                if capabilities is None or not self._node.context.ok():
                    return
                self._require_snapshot().publish_description_if_changed(
                    capabilities, connection_generation=generation
                )
            except Exception as error:
                self._report_publication_error("capability", error)

    def publish_command_status(self) -> None:
        if not self._is_active() or self.commands is None:
            return
        try:
            self.commands.publish_updates()
        except Exception as error:
            self._report_publication_error("command status", error)

    def publish_diagnostics(self) -> None:
        """Read the latest SDK caches independently of ROS state publication."""

        with self._gate.admit() as admitted:
            if not admitted or self.diagnostic_publisher is None:
                return
            try:
                device = self._device()
                snapshot = device.get_snapshot()
                health = device.get_health()
                verbose = self._node.get_parameter("diagnostics_verbose").value
                status = build_diagnostic_status(
                    node_name=self._node.get_fully_qualified_name(),
                    model=self._configuration.model,
                    active=self._is_active(),
                    health=health,
                    verbose=verbose,
                    driver_metrics=self._metrics.snapshot(),
                    command_rate_hz=self._configuration.device_config.command_rate_hz,
                    generation_base=self._require_snapshot().generation_base,
                )
                echo = getattr(self._node, "_angle_echo", None)
                if self._configuration.model == "A30":
                    reported = device._get_profile().identity.reported_side
                    status.values.extend(
                        [
                            KeyValue(
                                key="configured_side", value=self._configuration.side
                            ),
                            KeyValue(
                                key="side_source",
                                value="device"
                                if reported
                                else (
                                    "default_unverified"
                                    if self._node._side_defaulted
                                    else "explicit"
                                ),
                            ),
                        ]
                    )
                if echo is not None:
                    status.values.extend(
                        KeyValue(key=k, value=v) for k, v in echo.status().items()
                    )
                message = DiagnosticArray()
                message.header.stamp = self._node.get_clock().now().to_msg()
                message.status = [status]
                message.status.extend(
                    build_fault_diagnostics(
                        node_name=self._node.get_fully_qualified_name(),
                        model=self._configuration.model,
                        snapshot=snapshot,
                        force_stale=not self._require_snapshot().faults_are_current(
                            snapshot,
                            getattr(
                                getattr(self._node, "_collection_clock", None),
                                "revision",
                                0,
                            ),
                        ),
                        capabilities=self._configuration.declared_capabilities,
                        health=health,
                        verbose=verbose,
                    )
                )
                if self._node.context.ok():
                    self.diagnostic_publisher.publish(message)
            except Exception as error:
                self._report_publication_error("diagnostic", error)

    def cancel_active_timers(self) -> None:
        errors: list[BaseException] = []
        timeout_s = self._configuration.device_config.shutdown_timeout_s
        for worker in (self._state_worker, self._status_worker):
            try:
                worker.stop(timeout_s)
            except BaseException as error:
                errors.append(error)
        if self.description_timer is not None:
            try:
                self.description_timer.cancel()
            except BaseException as error:
                errors.append(error)
        if errors:
            raise RuntimeError("one or more periodic workers did not stop") from errors[
                0
            ]

    def destroy(self) -> None:
        """Drain every user before destroying entities, retaining failed owners."""

        errors: list[BaseException] = []
        try:
            self._state_worker.stop(
                self._configuration.device_config.shutdown_timeout_s
            )
        except BaseException as error:
            errors.append(error)
        try:
            self._status_worker.stop(
                self._configuration.device_config.shutdown_timeout_s
            )
        except BaseException as error:
            errors.append(error)
        try:
            self._gate.close(self._configuration.device_config.shutdown_timeout_s)
        except BaseException as error:
            errors.append(error)
        if self.management is not None:
            try:
                self.management.deactivate()
            except BaseException as error:
                errors.append(error)
        if errors:
            raise LifecycleError(
                "ROS workers or callbacks did not finish; entities were kept alive",
                operation="destroy_ros_interfaces",
                cause=errors[0],
            )
        for timer_name in (
            "description_timer",
            "diagnostic_timer",
        ):
            timer = getattr(self, timer_name)
            if timer is not None:
                try:
                    self._node.destroy_timer(timer)
                except BaseException as error:
                    errors.append(error)
                else:
                    setattr(self, timer_name, None)
        for attribute in ("management", "commands", "snapshot"):
            interface = getattr(self, attribute)
            if interface is None:
                continue
            try:
                interface.destroy()
            except BaseException as error:
                errors.append(error)
            else:
                setattr(self, attribute, None)
        if self.diagnostic_publisher is not None:
            try:
                self._node.destroy_publisher(self.diagnostic_publisher)
            except BaseException as error:
                errors.append(error)
            else:
                self.diagnostic_publisher = None
        if errors:
            raise LifecycleError(
                "one or more ROS interfaces did not shut down cleanly",
                operation="destroy_ros_interfaces",
                cause=errors[0],
            )

    def _create(self) -> None:
        self.snapshot = SnapshotPublisher(
            self._node,
            self._configuration.declared_capabilities,
        )
        self.snapshot.create()
        self.commands = CommandInterface(
            self._node,
            device=self._device,
            is_active=self._commands_allowed,
            on_accepted=self._metrics.record_command_success,
            on_error=self._record_command_error,
            shutdown_timeout_s=self._configuration.device_config.shutdown_timeout_s,
        )
        self.management = ManagementInterface(
            self._node,
            capabilities=self._configuration.declared_capabilities,
            device=self._device,
            is_active=self._commands_allowed,
            track=self._require_commands().track,
            shutdown_timeout_s=self._configuration.device_config.shutdown_timeout_s,
            worker_capacity=(self._configuration.device_config.discrete_queue_capacity),
            gate=self._gate,
        )
        if not self._configuration.auto_detect_l30:
            self.management.create()
        self.diagnostic_publisher = self._node.create_publisher(
            DiagnosticArray,
            "/diagnostics",
            STATE_QOS,
            event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
        )
        self.description_timer = self._node.create_timer(
            0.1,
            self.publish_runtime_description,
            # Metadata discovery can create/remove lifecycle publishers. Share
            # the lifecycle control group so managed-entity iteration is stable.
            callback_group=self._node.default_callback_group,
        )
        self.description_timer.cancel()
        self.diagnostic_timer = self._node.create_timer(
            self._timer_period(self._configuration.diagnostic_rate_hz),
            self.publish_diagnostics,
            callback_group=self._diagnostic_callback_group,
        )
        if self._configuration.diagnostic_rate_hz == 0:
            self.diagnostic_timer.cancel()

    def _record_command_error(self, error: BaseException) -> None:
        exception = error if isinstance(error, Exception) else RuntimeError(str(error))
        self._metrics.record_command_error(exception)
        self._node.get_logger().error(f"command rejected: {self._error_text(error)}")

    def _commands_allowed(self):
        echo = getattr(self._node, "_angle_echo", None)
        return self._is_active() and not (echo is not None and echo.enabled)

    def _require_snapshot(self) -> SnapshotPublisher:
        if self.snapshot is None:
            raise LifecycleError("state interface is not configured")
        return self.snapshot

    def _require_commands(self) -> CommandInterface:
        if self.commands is None:
            raise LifecycleError("command interface is not configured")
        return self.commands

    def _require_management(self) -> ManagementInterface:
        if self.management is None:
            raise LifecycleError("management interface is not configured")
        return self.management

    @staticmethod
    def _timer_period(rate_hz: float) -> float:
        return 1.0 if rate_hz == 0 else 1.0 / rate_hz

    @staticmethod
    def _set_timer_rate(timer: Any | None, rate_hz: float, *, enabled: bool) -> None:
        if timer is None:
            return
        if rate_hz == 0 or not enabled:
            timer.cancel()
            return
        timer.timer_period_ns = int(1_000_000_000 / rate_hz)
        timer.reset()


def _snapshot_revision(snapshot: HandSnapshot) -> tuple[int, int]:
    return snapshot.connection_generation, snapshot.snapshot_sequence


__all__ = ["DriverInterfaces"]
