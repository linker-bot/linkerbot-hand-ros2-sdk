"""Unsupported model objects must not appear as usable ROS endpoints."""

import time
from dataclasses import replace

import pytest
import rclpy
from fakes_v1 import RuntimeFactory
from linkerbot_hand import HandDevice
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.client import HandCommandClient
from linkerbot_hand_ros.conversion import device_description_to_message
from linkerbot_hand_ros.node import LinkerbotHandNode
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter

from linkerbot_hand_msgs.srv import GetStallProtection


def _published_topics(node):
    # Local publishers are registered before DDS updates its discovery graph.
    return {publisher.topic_name for publisher in node.publishers}


@pytest.mark.parametrize("model", ["O30", "L6", "O6"])
def test_hop_driver_and_default_client_expose_only_supported_objects(model):
    rclpy.init()
    factory = RuntimeFactory()

    def build(configuration):
        return HandDevice(
            model=configuration.model,
            side=configuration.side,
            protocol=configuration.declared_capabilities.protocol,
            config=configuration.device_config,
            transport=object(),
            runtime_factory=factory,
        )

    namespace = f"/hop_graph_{model.lower()}"
    root = f"{namespace}/linkerbot_hand"
    driver = LinkerbotHandNode(device_factory=build, namespace=namespace)
    observer = Node("capability_graph_observer")
    client = HandCommandClient(observer, root)
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(observer)
    try:
        assert not client._raw_publishers
        result = driver.set_parameters_atomically(
            [
                Parameter("model", value=model),
                Parameter("side", value="right"),
                Parameter("protocol", value="hop"),
            ]
        )
        assert result.successful, result.reason
        assert driver.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert driver.trigger_activate() == TransitionCallbackReturn.SUCCESS
        deadline = time.monotonic() + 4.0
        while not client.is_ready("speeds") and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert client.is_ready("speeds")
        # DDS graph caches converge independently for each participant.
        # Readiness uses the observer's cache; also wait for the driver's cache
        # before asserting which endpoints it owns.
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            subscriptions = {
                name
                for name, _ in driver.get_subscriber_names_and_types_by_node(
                    driver.get_name(), driver.get_namespace()
                )
            }
            if f"{root}/command/speeds" in subscriptions:
                break
            executor.spin_once(timeout_sec=0.02)
        assert f"{root}/command/speeds" in subscriptions
        commands = {
            name.removeprefix(f"{root}/command/")
            for name, _ in observer.get_publisher_names_and_types_by_node(
                observer.get_name(), observer.get_namespace()
            )
            if name.startswith(f"{root}/command/")
        }
        services = {
            name
            for name, _ in driver.get_service_names_and_types_by_node(
                driver.get_name(), driver.get_namespace()
            )
        }
        states = {
            name
            for name, _ in driver.get_publisher_names_and_types_by_node(
                driver.get_name(), driver.get_namespace()
            )
        }
        unsupported_commands = {"accelerations", "torques_limits", "motion_times"}
        unsupported_states = {
            "configured_accelerations",
            "voltages",
            "torques",
            "torques_limits",
            "motion_times",
        }
        unsupported_getters = {
            "get_configured_accelerations",
            "get_torques_limits",
            "get_motion_times",
        }
        if model == "O30":
            assert commands.isdisjoint(unsupported_commands | {"torques"})
            assert subscriptions.isdisjoint(
                {
                    f"{root}/command/{name}"
                    for name in unsupported_commands | {"torques"}
                }
            )
            assert states.isdisjoint(
                {f"{root}/state/{name}" for name in unsupported_states}
            )
            assert services.isdisjoint(
                {f"{root}/{name}" for name in unsupported_getters}
            )
            assert f"{root}/set_stall_detection_times" in services
            assert f"{root}/set_stall_hold_currents" in services
            assert f"{root}/set_stall_thresholds" in services
            assert f"{root}/get_stall_thresholds" in services
            for name in ("torques_hz", "voltage_hz"):
                assert not driver.set_parameters_atomically(
                    [Parameter(name, value=1.0)]
                ).successful
            from linkerbot_hand.api._readings import _RawVectorSample
            from sample_data import native_meta

            factory.runtime.snapshot = replace(
                factory.runtime.snapshot,
                snapshot_sequence=factory.runtime.snapshot.snapshot_sequence + 1,
                stall_detection_times=_RawVectorSample(
                    (1,) * 20, native_meta(2), "StallDetectionTimeSample"
                ),
                stall_thresholds=_RawVectorSample(
                    (2,) * 20, native_meta(3), "StallThresholdSample"
                ),
                stall_hold_currents=_RawVectorSample(
                    (1,) * 20, native_meta(), "StallHoldCurrentSample"
                ),
            )
            response = driver._interfaces.management._get_stall_protection(
                GetStallProtection.Request(timeout_s=0.5),
                GetStallProtection.Response(),
            )
            assert response.success, response.message
            assert list(response.thresholds) == [2.0] * 20
            assert (response.header.stamp.sec, response.header.stamp.nanosec) == (
                1,
                123,
            )
            assert len(response.detection_times) == 20
            assert len(response.hold_currents) == 20
            assert factory.runtime.read_count == 3
        else:
            assert "torques_limits" in commands
            assert f"{root}/command/torques_limits" in subscriptions
            assert states.issuperset(
                {f"{root}/state/{name}" for name in ("voltages", "torques")}
            )
            assert services.issuperset(
                {f"{root}/{name}" for name in unsupported_getters}
            )
    finally:
        executor.shutdown()
        client.destroy()
        driver.destroy_node()
        observer.destroy_node()
        rclpy.try_shutdown()


def test_client_rolls_back_publishers_when_capability_update_fails(monkeypatch):
    rclpy.init()
    node = Node("capability_update_failure_client")
    client = HandCommandClient(node)

    def verified(model):
        profile = get_declared_capabilities(model, side="right", protocol="hop")
        return device_description_to_message(
            replace(profile, identity=replace(profile.identity, verified=True))
        )

    try:
        o30 = verified("O30")
        client._update_description(o30)
        publishers = dict(client._raw_publishers)
        names = _published_topics(node)
        create_publisher = node.create_publisher

        def fail_after_partial_creation(kind, topic, *args, **kwargs):
            if topic.endswith("/torques"):
                raise RuntimeError("publisher construction failed")
            return create_publisher(kind, topic, *args, **kwargs)

        monkeypatch.setattr(node, "create_publisher", fail_after_partial_creation)
        with pytest.raises(RuntimeError, match="publisher construction failed"):
            client._update_description(verified("L6"))
        assert client._description is o30
        assert client._raw_publishers == publishers
        assert _published_topics(node) == names
        monkeypatch.setattr(node, "create_publisher", create_publisher)
        client._update_description(verified("L6"))
        assert "torques" in client._raw_publishers
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


def test_client_creates_only_requested_supported_publishers():
    rclpy.init()
    node = Node("selected_capabilities_client")
    client = HandCommandClient(node, command_semantics=("speeds",))
    try:
        profile = get_declared_capabilities("L6", side="right", protocol="hop")
        client._update_description(
            device_description_to_message(
                replace(profile, identity=replace(profile.identity, verified=True))
            )
        )
        names = {name for name in _published_topics(node) if "/command/" in name}
        assert names == {"/linkerbot_hand/command/speeds"}
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


def test_client_removes_obsolete_publishers_after_capability_changes():
    rclpy.init()
    node = Node("capability_changes_client")
    client = HandCommandClient(node)
    try:
        l6 = get_declared_capabilities("L6", side="right", protocol="hop")
        o30 = get_declared_capabilities("O30", side="right")
        for profile in (l6, o30, l6):
            client._update_description(
                device_description_to_message(
                    replace(profile, identity=replace(profile.identity, verified=True))
                )
            )
            names = _published_topics(node)
            topic = "/linkerbot_hand/command/torques_limits"
            assert (topic in names) == (profile is l6)
        client._update_description(device_description_to_message(l6))
        assert not client._raw_publishers
        client.destroy()
        client._update_description(device_description_to_message(l6))
        assert not client._raw_publishers
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
