"""Publish immutable SDK snapshots without producing device I/O."""

from __future__ import annotations

import threading

from linkerbot_hand import (
    AngleFeedbackPolicy,
    DataOrigin,
    HandSnapshot,
    TelemetrySemantic,
)
from linkerbot_hand.api.sensor_info import sensor_info_from_profile
from linkerbot_hand.capabilities.types import DeviceCapabilities
from rclpy.lifecycle import LifecycleNode

from linkerbot_hand_msgs import msg as ros_messages
from linkerbot_hand_msgs.msg import (
    HandDeviceDescription,
    HandDeviceInfo,
    HandForceField,
    HandJointState,
    HandStallProtectionState,
    HandStateTelemetry,
)

from .conversion import (
    device_description_to_message,
    device_info_to_message,
    force_field_to_message,
    make_angle_message,
    stall_protection_to_message,
    update_angle_message,
)
from .conversion.state import (
    fault_state_to_message,
    state_telemetry_to_message,
)
from .qos import HIGH_RATE_PUBLISHER_EVENTS, METADATA_QOS, STATE_QOS

_SAMPLE_ATTRIBUTES = {
    TelemetrySemantic.MEASURED_SPEEDS: "measured_speeds",
    TelemetrySemantic.CURRENTS: "currents",
    TelemetrySemantic.TORQUES: "torques",
    TelemetrySemantic.TEMPERATURES: "temperatures",
    TelemetrySemantic.VOLTAGES: "voltages",
}
_STALL_ATTRIBUTES = (
    "stall_detection_times",
    "stall_thresholds",
    "stall_hold_currents",
)


class SnapshotPublisher:
    """Own state publishers and suppress duplicate cached samples."""

    def __init__(
        self,
        node: LifecycleNode,
        capabilities: DeviceCapabilities,
    ) -> None:
        if not isinstance(capabilities, DeviceCapabilities):
            raise TypeError("capabilities must be DeviceCapabilities")
        self._node = node
        self._lock = threading.RLock()
        self._declared_capabilities = capabilities
        self._plain_publishers = []
        self._lifecycle_publishers = []
        self._telemetry_publishers = {}
        self._force_field_publishers = {}
        self._published: dict[str, object] = {}
        self._generation = 0
        self._generation_base = 0
        self._published_generation = -1
        self._clock_floors = {}
        self._session = self._fault_session = (
            None,
            getattr(getattr(node, "_collection_clock", None), "revision", 0),
        )
        self._fault_clock_floor = 0
        self._fault_publisher = None
        self._joint_states_publisher = None
        self._published_capabilities: DeviceCapabilities | None = None
        self._set_conversion_capabilities(capabilities)

    def create(self) -> SnapshotPublisher:
        """Allocate publishers after the driver has retained this owner."""

        node = self._node
        capabilities = self._declared_capabilities
        plain_publishers = self._plain_publishers
        lifecycle_publishers = self._lifecycle_publishers
        telemetry_publishers = self._telemetry_publishers
        try:
            capabilities_publisher = node.create_publisher(
                HandDeviceDescription,
                "~/_internal/description",
                METADATA_QOS,
                event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
            )
            plain_publishers.append(capabilities_publisher)
            device_info_publisher = node.create_publisher(
                HandDeviceInfo,
                "~/device_info",
                METADATA_QOS,
                event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
            )
            plain_publishers.append(device_info_publisher)
            angles_publisher = node.create_lifecycle_publisher(
                HandJointState,
                "~/state/angles",
                STATE_QOS,
                event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
            )
            lifecycle_publishers.append(angles_publisher)
            if node.get_parameter("publish_joint_states").value:
                from sensor_msgs.msg import JointState

                self._joint_states_publisher = node.create_lifecycle_publisher(
                    JointState,
                    "~/joint_states",
                    STATE_QOS,
                    event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
                )
                lifecycle_publishers.append(self._joint_states_publisher)
            for semantic in _SAMPLE_ATTRIBUTES:
                # Declared presence on purpose, not ``telemetry_supported()``.
                # Publishers are built once per configure from the declared
                # profile; a channel the firmware later turns out not to answer
                # keeps its publisher and simply goes silent, so that a
                # reconnect which re-verifies the channel does not find it
                # without one.
                if capabilities.telemetry_channel(semantic) is None:
                    continue
                publisher = node.create_lifecycle_publisher(
                    HandStateTelemetry,
                    f"~/state/{semantic.value}",
                    STATE_QOS,
                    event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
                )
                telemetry_publishers[semantic] = publisher
                lifecycle_publishers.append(publisher)
            if (
                capabilities.model == "O30"
                and capabilities.telemetry_channel(TelemetrySemantic.FAULTS) is not None
                and hasattr(ros_messages, "HandFaultState")
            ):
                self._fault_publisher = node.create_lifecycle_publisher(
                    ros_messages.HandFaultState,
                    "~/state/faults",
                    STATE_QOS,
                    event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
                )
                lifecycle_publishers.append(self._fault_publisher)
            stall_publisher = None
            if capabilities.stall_protection is not None:
                stall_publisher = node.create_lifecycle_publisher(
                    HandStallProtectionState,
                    "~/state/stall_protection",
                    METADATA_QOS,
                    event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
                )
                lifecycle_publishers.append(stall_publisher)
        except Exception:
            self.destroy()
            raise
        self._capabilities_publisher = capabilities_publisher
        self._device_info_publisher = device_info_publisher
        self._angles_publisher = angles_publisher
        self._telemetry_publishers = telemetry_publishers
        try:
            self._sync_force_publishers(capabilities)
        except Exception:
            self.destroy()
            raise
        self._stall_publisher = stall_publisher
        return self

    def publish_description(
        self,
        capabilities: DeviceCapabilities,
        *,
        connection_generation: int | None = None,
    ) -> None:
        """Publish low-rate layout before samples using that layout."""
        with self._lock:
            if connection_generation is not None:
                if connection_generation < self._generation:
                    return
                self._generation = connection_generation
            self._sync_force_publishers(capabilities)
            self._capabilities_publisher.publish(
                device_description_to_message(
                    capabilities, connection_generation=self.connection_generation
                )
            )
            self._published_capabilities = capabilities
            self._published_generation = self._generation
            self._set_conversion_capabilities(capabilities)

    def publish_description_if_changed(
        self,
        capabilities: DeviceCapabilities,
        *,
        connection_generation: int | None = None,
    ) -> bool:
        with self._lock:
            generation = (
                self._generation
                if connection_generation is None
                else connection_generation
            )
            if generation < self._generation or (
                capabilities == self._published_capabilities
                and self._published_generation == generation
            ):
                return False
            self.publish_description(capabilities, connection_generation=generation)
            return True

    def publish_snapshot(
        self,
        snapshot: HandSnapshot,
        *,
        ros_now_ns: int | None = None,
        angle_feedback_policy: AngleFeedbackPolicy,
        angle_origin: DataOrigin | None = None,
        capabilities: DeviceCapabilities | None = None,
        clock_revision: int = 0,
    ) -> int:
        """Publish each acquisition once; tactile conversion follows subscriber demand."""
        with self._lock:
            # Description callbacks can see reconnect before state callbacks.
            if snapshot.connection_generation < self._generation:
                return 0
            session = (snapshot.connection_generation, clock_revision)
            if session != self._session:
                if clock_revision != self._session[1]:
                    # Reject all cached values observed across a clock-domain change.
                    self._clock_floors = {
                        "angles": snapshot.angles.meta.sequence
                        if snapshot.angles
                        else 0
                    }
                    self._clock_floors["joint_states"] = self._clock_floors["angles"]
                    for semantic, attribute in _SAMPLE_ATTRIBUTES.items():
                        sample = getattr(snapshot, attribute)
                        self._clock_floors[semantic.value] = (
                            0 if sample is None else sample.meta.sequence
                        )
                    if snapshot.force:
                        self._clock_floors.update(
                            {
                                f"force_{f.name}": f.meta.sequence
                                for f in snapshot.force.fields
                            }
                        )
                    if snapshot.device_info:
                        self._clock_floors["device_info"] = (
                            snapshot.device_info.meta.sequence
                        )
                    self._clock_floors["stall"] = tuple(
                        None
                        if (sample := getattr(snapshot, name)) is None
                        else sample.meta.sequence
                        for name in _STALL_ATTRIBUTES
                    )
                elif snapshot.connection_generation != self._session[0]:
                    self._clock_floors.clear()
                self._session = session
                self._generation = snapshot.connection_generation
                self._published.clear()
            if capabilities is not None:
                self.publish_description_if_changed(capabilities)
            generation = self.connection_generation
            publications = 0
            angles = snapshot.angles
            if angles is not None and not (
                angle_feedback_policy is AngleFeedbackPolicy.QUERY_ONLY
                and angle_origin is DataOrigin.DEVICE_COMMAND_FEEDBACK
            ):
                if self._changed("angles", angles.meta.sequence):
                    update_angle_message(
                        self._angle_message,
                        angles,
                        self._conversion_capabilities,
                        connection_generation=generation,
                    )
                    self._angles_publisher.publish(self._angle_message)
                    self._published["angles"] = angles.meta.sequence
                    publications += 1
                if self._joint_states_publisher is not None and self._changed(
                    "joint_states", angles.meta.sequence
                ):
                    self._joint_states_publisher.publish(self._joint_state(angles))
                    self._published["joint_states"] = angles.meta.sequence
                    publications += 1
            for semantic, attribute in _SAMPLE_ATTRIBUTES.items():
                sample = getattr(snapshot, attribute)
                publisher = self._telemetry_publishers.get(semantic)
                capability = self._telemetry_capabilities.get(semantic)
                if (
                    sample is None
                    or publisher is None
                    or capability is None
                    or not self._changed(semantic.value, sample.meta.sequence)
                ):
                    continue
                publisher.publish(state_telemetry_to_message(sample, capability))
                self._published[semantic.value] = sample.meta.sequence
                publications += 1
            faults = snapshot.fault_statuses
            if (
                self._fault_publisher is not None
                and faults is not None
                # Older revisions use 0x0C for valid joints, not fault flags.
                and self._conversion_capabilities.identity.verified
                and self._conversion_capabilities.identity.protocol_version == "0.0.4"
                and self.faults_are_current(snapshot, clock_revision)
                and self._changed("faults", faults.meta.sequence)
            ):
                self._fault_publisher.publish(
                    fault_state_to_message(
                        faults, self._conversion_capabilities.joint_names
                    )
                )
                self._published["faults"] = faults.meta.sequence
                publications += 1
            force = snapshot.force
            if force is not None:
                for field in force.fields:
                    key = f"force_{field.name}"
                    publisher = self._force_field_publishers.get(field.name)
                    if (
                        publisher is not None
                        and self._changed(key, field.meta.sequence)
                        and publisher.get_subscription_count() > 0
                    ):
                        publisher.publish(
                            force_field_to_message(
                                field,
                                layout=self._force_layouts.get(field.name, ()),
                                transpose=self._conversion_capabilities.model == "L20"
                                and field.name == "fn"
                                and self._force_shapes.get(field.name) == (12, 6),
                            )
                        )
                        self._published[key] = field.meta.sequence
                        publications += 1
            stall_key = tuple(
                None
                if (sample := getattr(snapshot, attribute)) is None
                else sample.meta.sequence
                for attribute in _STALL_ATTRIBUTES
            )
            if self._stall_publisher is not None and self._changed("stall", stall_key):
                message = stall_protection_to_message(
                    snapshot,
                    self._conversion_capabilities,
                    connection_generation=generation,
                )
                if message is not None:
                    self._stall_publisher.publish(message)
                    self._published["stall"] = stall_key
                    publications += 1
            info = snapshot.device_info
            if info is not None and self._changed("device_info", info.meta.sequence):
                self._device_info_publisher.publish(device_info_to_message(info))
                self._published["device_info"] = info.meta.sequence
                publications += 1
            return publications

    def _changed(self, key: str, value: object) -> bool:
        if self._published.get(key) == value:
            return False
        floor = self._clock_floors.get(key)
        if floor is None:
            return True
        if isinstance(value, tuple):
            return all(
                (new is None and old is None)
                or (new is not None and (old is None or new > old))
                for new, old in zip(value, floor, strict=True)
            )
        return value > floor

    def _joint_state(self, angles):
        from sensor_msgs.msg import JointState

        # Deliberate raw-count view: no conversion, names, velocity or effort.
        message = JointState(position=[float(value) for value in angles.raw])
        message.header.stamp.sec = angles.meta.collected_at.sec
        message.header.stamp.nanosec = angles.meta.collected_at.nanosec
        return message

    def faults_are_current(self, snapshot, clock_revision):
        """Reject samples cached across a ROS clock change in both fault outputs."""
        with self._lock:
            if snapshot is None:
                return False
            sample = snapshot.fault_statuses
            session = (snapshot.connection_generation, clock_revision)
            if session != self._fault_session:
                self._fault_clock_floor = (
                    sample.meta.sequence
                    if sample is not None
                    and self._fault_session[0] in (None, session[0])
                    and self._fault_session[1] != clock_revision
                    else 0
                )
                self._fault_session = session
            return sample is not None and sample.meta.sequence > self._fault_clock_floor

    @property
    def connection_generation(self) -> int:
        return self._generation_base + self._generation

    @property
    def generation_base(self) -> int:
        return self._generation_base

    def new_connection(self) -> None:
        """Rebase SDK generations only after all old callbacks have drained."""
        with self._lock:
            self._generation_base = self.connection_generation
            self._generation = 0
            self._published_generation = -1
            self._published.clear()
            self._clock_floors.clear()
            self._session = self._fault_session = (
                None,
                getattr(getattr(self._node, "_collection_clock", None), "revision", 0),
            )
            self._fault_clock_floor = 0

    def reset(self) -> None:
        """Force the current cache to be emitted after the next activation."""

        with self._lock:
            self._published.clear()

    def destroy(self) -> None:
        """Destroy every publisher owned by this interface."""

        with self._lock:
            while self._lifecycle_publishers:
                self._node.destroy_lifecycle_publisher(self._lifecycle_publishers[-1])
                self._lifecycle_publishers.pop()
            while self._plain_publishers:
                self._node.destroy_publisher(self._plain_publishers[-1])
                self._plain_publishers.pop()
            self._telemetry_publishers.clear()
            self._fault_publisher = None
            self._force_field_publishers.clear()
            self._published.clear()
            self._published_capabilities = None

    def _sync_force_publishers(self, capabilities: DeviceCapabilities) -> None:
        """Update the actual field set under the publication/lifecycle owner lock."""
        wanted = {
            field.name for field in capabilities.force_fields if field.supported is True
        }
        info = sensor_info_from_profile(capabilities) if wanted else {}
        self._force_layouts = {}
        self._force_shapes = {}
        for name in wanted:
            sensors = [sensor for sensor in info.values() if name in sensor.fields]
            layouts = {sensor.layout for sensor in sensors}
            if len(layouts) != 1 or not (layout := next(iter(layouts))):
                continue
            self._force_layouts[name] = layout
            self._force_shapes[name] = (len(layout), len(layout[0]))
        for name in set(self._force_field_publishers) - wanted:
            publisher = self._force_field_publishers[name]
            self._node.destroy_lifecycle_publisher(publisher)
            self._lifecycle_publishers.remove(publisher)
            del self._force_field_publishers[name]
            self._published.pop(f"force_{name}", None)
        for name in (
            field.name for field in capabilities.force_fields if field.name in wanted
        ):
            if name in self._force_field_publishers:
                continue
            publisher = self._node.create_lifecycle_publisher(
                HandForceField,
                f"~/state/force_{name}",
                STATE_QOS,
                event_callbacks=HIGH_RATE_PUBLISHER_EVENTS,
            )
            # Retain ownership before activation: failures still reach destroy().
            self._lifecycle_publishers.append(publisher)
            self._force_field_publishers[name] = publisher
            if self._angles_publisher.is_activated:
                publisher.on_activate(None)

    def _set_conversion_capabilities(
        self,
        capabilities: DeviceCapabilities,
    ) -> None:
        """Cache immutable lookup tables outside the high-rate publish path."""

        self._conversion_capabilities = capabilities
        if not hasattr(self, "_angle_message") or len(self._angle_message.raw) != len(
            capabilities.joints
        ):
            self._angle_message = make_angle_message(capabilities)
        self._telemetry_capabilities = {
            semantic: capability
            for semantic in _SAMPLE_ATTRIBUTES
            if (capability := capabilities.telemetry_channel(semantic)) is not None
        }


__all__ = ["SnapshotPublisher"]
