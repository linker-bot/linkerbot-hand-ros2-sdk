"""Configuration stays on services; continuous control stays on topics."""

import threading
import time

import pytest
import rclpy
import test_limit_compensations
from fakes_v1 import DeviceBuilder, FakeRuntime
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from linkerbot_hand import (
    CommandSemantic,
    ErrorCode,
    HandDevice,
    ProtocolKind,
    TelemetrySemantic,
)
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.executor import MultiThreadedExecutor
from linkerbot_hand_ros.node import LinkerbotHandNode
from linkerbot_hand_ros.transport_factory import create_hand_device
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter

from linkerbot_hand_ros import management as management_module

activate = test_limit_compensations.activate
rig = test_limit_compensations.rig

from linkerbot_hand_msgs.msg import HandJointCommand, HandStallProtectionState
from linkerbot_hand_msgs.srv import SetRawValues, SubmitCommand

CONTROLS = ("angles", "speeds", "current_limits", "torques_limits", "torques")
CONFIG = (
    "accelerations",
    "motion_times",
    "limit_compensations",
    "position_kp",
    "position_kd",
    "torque_kd",
)
CONFIG_STATES = (
    "configured_speeds",
    "configured_accelerations",
    "current_limits",
    "torques_limits",
    "motion_times",
    "limit_compensations",
    "position_kp",
    "position_kd",
    "torque_kd",
)


@pytest.mark.parametrize(
    "model,protocol",
    [
        ("L6", "legacy"),
        ("O6", "legacy"),
        ("L20Lite", "legacy"),
        ("L20", "legacy"),
        ("L30", "legacy"),
        ("O30", "hop"),
        ("L6", "hop"),
        ("O6", "hop"),
    ],
)
def test_model_endpoints_separate_configuration_from_live_state(model, protocol):
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        assert node.set_parameters_atomically(
            [
                Parameter("model", value=model),
                Parameter("protocol", value=protocol),
                Parameter("side", value="" if model == "L30" else "right"),
            ]
        ).successful
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert builder.runtime_factories[-1].calls == 0
        profile = node._require_device()._get_profile()
        services = {
            node.resolve_service_name(s.srv_name)
            for s in node._interfaces.management._services
        }
        for name in CONFIG:
            assert (f"/linkerbot_hand/set_{name}" in services) == (
                profile.command(CommandSemantic(name)) is not None
            )
        for name in CONFIG_STATES:
            assert (
                TelemetrySemantic(name)
                not in node._interfaces.snapshot._telemetry_publishers
            )
            assert (f"/linkerbot_hand/get_{name}" in services) == (
                profile.telemetry_channel(TelemetrySemantic(name)) is not None
            )
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        topics = {s.topic_name for s in node._interfaces.commands._subscriptions}
        assert topics == {
            f"/linkerbot_hand/command/{name}"
            for name in CONTROLS
            if profile.command(CommandSemantic(name)) is not None
        }
        assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert not node._interfaces.commands._subscriptions
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("protocol", ["legacy", "l30_z"])
def test_manual_l30_binds_control_and_services_after_open(protocol, monkeypatch):
    if protocol == "l30_z" and not hasattr(ProtocolKind, "L30_Z"):
        pytest.skip("L30-Z SDK required")
    profile = get_declared_capabilities("L30", protocol=protocol)

    def runtime(**options):
        options["capabilities"] = profile
        return FakeRuntime(**options)

    def make_hand(**kwargs):
        assert kwargs["protocol"] is None
        return HandDevice(**kwargs, runtime_factory=runtime)

    rclpy.init()
    node = LinkerbotHandNode(
        device_factory=lambda config: create_hand_device(
            config, device_factory=make_hand
        ),
        parameter_overrides=[Parameter("model", value="L30")],
    )
    try:
        assert node.get_parameter("side").value == ""
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        interfaces = node._interfaces
        assert not interfaces.management._services
        descriptions = []
        monkeypatch.setattr(
            interfaces.snapshot._capabilities_publisher, "publish", descriptions.append
        )
        for _ in range(2):
            descriptions.clear()
            assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
            generation = node._require_device().get_snapshot().connection_generation
            assert [m.connection_generation for m in descriptions] == [generation]
            assert descriptions[0].verified
            services = [
                s.srv_name.rsplit("/", 1)[-1] for s in interfaces.management._services
            ]
            assert len(services) == len(set(services))
            topics = {
                s.topic_name.rsplit("/", 1)[-1]
                for s in interfaces.commands._subscriptions
            }
            assert ("torques" in topics) == (protocol == "l30_z")
            assert ("current_limits" in topics) == (protocol == "legacy")
            assert ("get_configured_torques" in services) == (protocol == "l30_z")
            assert ("get_current_limits" in services) == (protocol == "legacy")
            assert ("calibrate" in services) == (protocol == "legacy")
            actual = interfaces.snapshot._published_capabilities
            assert actual.identity.verified and actual.protocol is profile.protocol
            assert actual.joints == profile.joints
            assert node.set_parameters_atomically(
                [Parameter("faults_hz", value=2.0)]
            ).successful
            assert (
                node._configuration.declared_capabilities.protocol is profile.protocol
            )
            assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_first_description_matches_the_active_connection(rig, monkeypatch):
    node, _ = rig
    assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
    descriptions = []
    monkeypatch.setattr(
        node._interfaces.snapshot._capabilities_publisher,
        "publish",
        descriptions.append,
    )
    assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    generation = node._require_device().get_snapshot().connection_generation
    assert [m.connection_generation for m in descriptions] == [generation]
    assert descriptions[0].verified


def test_command_waiting_for_parameters_cannot_cross_reactivation(rig, monkeypatch):
    node, builder = rig
    activate(node)
    callback = next(
        s.callback
        for s in node._interfaces.commands._subscriptions
        if s.topic_name.endswith("/angles")
    )
    message = HandJointCommand(
        client_id=1,
        user_sequence=1,
        representation=HandJointCommand.REPRESENTATION_PERCENT,
        values=[50.0] * len(builder.latest_runtime.capabilities.joints),
    )
    waiting = threading.Event()
    lock = node._parameter_lock

    class ObservedLock:
        def __enter__(self):
            waiting.set()
            lock.acquire()

        def __exit__(self, *args):
            lock.release()

    monkeypatch.setattr(node, "_parameter_lock", ObservedLock())
    worker = threading.Thread(target=callback, args=(message,))
    try:
        with lock:
            worker.start()
            assert waiting.wait(timeout=2)
            assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
            assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
    finally:
        worker.join(timeout=2)
    assert not worker.is_alive()
    assert not builder.latest_runtime.submissions


def test_old_l30_subscription_cannot_command_a_replacement_hand():
    if not hasattr(ProtocolKind, "L30_Z"):
        pytest.skip("L30-Z SDK required")
    protocols = iter(("legacy", "l30_z"))
    runtimes = []

    def runtime(**options):
        options["capabilities"] = get_declared_capabilities(
            "L30", protocol=next(protocols)
        )
        runtimes.append(FakeRuntime(**options))
        return runtimes[-1]

    def angles_callback():
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        return next(
            s.callback
            for s in node._interfaces.commands._subscriptions
            if s.topic_name.endswith("/angles")
        )

    rclpy.init()
    node = LinkerbotHandNode(
        device_factory=lambda config: create_hand_device(
            config,
            device_factory=lambda **kw: HandDevice(**kw, runtime_factory=runtime),
        ),
        parameter_overrides=[Parameter("model", value="L30")],
    )
    try:
        stale = angles_callback()
        assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
        assert node.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
        current = angles_callback()
        message = HandJointCommand(
            client_id=1,
            user_sequence=1,
            representation=HandJointCommand.REPRESENTATION_PERCENT,
            values=[50.0] * 17,
        )
        stale(message)
        assert not runtimes[-1].submissions
        current(message)
        assert len(runtimes[-1].submissions) == 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_manual_l30_retry_cannot_activate_with_partial_management_services(monkeypatch):
    rclpy.init()
    node = LinkerbotHandNode(
        device_factory=DeviceBuilder(),
        parameter_overrides=[Parameter("model", value="L30")],
    )
    try:
        assert node.trigger_configure() == TransitionCallbackReturn.SUCCESS
        management = node._interfaces.management
        create_service = node.create_service

        def fail_second_service(*args, **kwargs):
            if management._services:
                raise RuntimeError("registration failed")
            return create_service(*args, **kwargs)

        def fail_cleanup(service):
            raise RuntimeError("cleanup failed")

        with monkeypatch.context() as blocked:
            blocked.setattr(node, "destroy_service", fail_cleanup)
            with monkeypatch.context() as registration:
                registration.setattr(node, "create_service", fail_second_service)
                assert node.trigger_activate() == TransitionCallbackReturn.FAILURE
            assert len(management._services) == 1
            assert node.trigger_activate() == TransitionCallbackReturn.FAILURE
            assert not management.worker_active

        assert node.trigger_activate() == TransitionCallbackReturn.SUCCESS
        names = [s.srv_name.rsplit("/", 1)[-1] for s in management._services]
        assert len(names) == len(set(names))
        assert {"get_device_info", "enable", "disable", "calibrate"} <= set(names)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("name", ["accelerations", "motion_times"])
def test_new_setters_admit_without_saving_and_reject_after_deactivation(rig, name):
    node, builder = rig
    assert node.set_parameters_atomically(
        [
            Parameter("model", value="O6"),
            Parameter("protocol", value="hop" if name == "motion_times" else "legacy"),
        ]
    ).successful
    activate(node)
    runtime = builder.latest_runtime
    spec = runtime.capabilities.command(CommandSemantic(name))
    assert spec is not None
    values = [float(spec.range_for(i).minimum) for i in range(len(spec.channels))]
    request = SetRawValues.Request(user_sequence=42, raw=values)
    response = node._interfaces.management._set_raw_values(
        name, request, SetRawValues.Response()
    )
    assert response.accepted and response.command_id > 0
    assert runtime.submissions == [
        (CommandSemantic(name), tuple(int(v) for v in values))
    ]
    assert not runtime.operations
    assert node.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    rejected = node._interfaces.management._set_raw_values(
        name, request, SetRawValues.Response()
    )
    assert (
        not rejected.accepted
        and rejected.error_code == ErrorCode.DEVICE_NOT_READY.value
    )
    assert len(runtime.submissions) == 1


@pytest.mark.parametrize("name", ["accelerations", "motion_times"])
@pytest.mark.parametrize("values", [[], [1.0] * 5, [-1.0] * 6, [1e10] * 6, [0.5] * 6])
def test_new_setters_validate_before_sdk_admission(rig, name, values):
    node, builder = rig
    assert node.set_parameters_atomically(
        [
            Parameter("model", value="O6"),
            Parameter("protocol", value="hop" if name == "motion_times" else "legacy"),
        ]
    ).successful
    activate(node)
    response = node._interfaces.management._set_raw_values(
        name, SetRawValues.Request(raw=values), SetRawValues.Response()
    )
    assert not response.accepted and response.error_code == ErrorCode.VALIDATION.value
    assert not builder.latest_runtime.submissions


def test_stall_configuration_reaches_a_late_subscriber_without_republishing(rig):
    from dataclasses import replace

    from linkerbot_hand.api._readings import _RawVectorSample
    from linkerbot_hand_ros.qos import METADATA_QOS
    from sample_data import native_meta

    from linkerbot_hand_msgs.srv import GetStallProtection

    driver, builder = rig
    assert driver.set_parameters_atomically(
        [Parameter("model", value="L20Lite")]
    ).successful
    activate(driver)
    # Stop the state worker so this test can prove delivery of the one retained sample.
    driver._interfaces._state_worker.stop(1.0)
    runtime = builder.latest_runtime
    runtime.snapshot = replace(
        runtime.snapshot,
        snapshot_sequence=runtime.snapshot.snapshot_sequence + 1,
        **{
            name: _RawVectorSample(
                (value,) * 10, native_meta({1: 7, 2: 5, 3: 6}[value]), sample_name
            )
            for value, (name, sample_name) in enumerate(
                (
                    ("stall_detection_times", "StallDetectionTimeSample"),
                    ("stall_thresholds", "StallThresholdSample"),
                    ("stall_hold_currents", "StallHoldCurrentSample"),
                ),
                1,
            )
        },
    )
    publisher = driver._interfaces.snapshot
    driver._interfaces._publish_snapshot(driver._require_device().get_snapshot())
    assert "stall" in publisher._published
    received = []
    observer = Node("late_stall_observer")
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    try:
        observer.create_subscription(
            HandStallProtectionState,
            "/linkerbot_hand/state/stall_protection",
            received.append,
            METADATA_QOS,
        )
        deadline = time.monotonic() + 4.0
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert received
        assert list(received[0].detection_times) == [1.0] * 10
        assert (received[0].header.stamp.sec, received[0].header.stamp.nanosec) == (
            5,
            123,
        )
        assert list(received[0].hold_currents) == [3.0] * 10
        assert not runtime.read_count
        response = driver._interfaces.management._get_stall_protection(
            GetStallProtection.Request(timeout_s=0.5), GetStallProtection.Response()
        )
        assert response.success, response.message
        assert list(response.thresholds) == [2.0] * 10
        assert (response.header.stamp.sec, response.header.stamp.nanosec) == (5, 123)
    finally:
        executor.shutdown()
        observer.destroy_node()


def _spin_until(executor, predicate, timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        executor.spin_once(timeout_sec=0.01)
    return predicate()


@pytest.mark.parametrize(
    "name,protocol,service_type,route_name",
    [
        ("accelerations", "legacy", SetRawValues, "route_raw_command"),
        ("motion_times", "hop", SetRawValues, "route_raw_command"),
        ("save_parameters", "legacy", SubmitCommand, "route_discrete_operation"),
    ],
)
def test_service_submission_and_tracking_finish_before_deactivation(
    name, protocol, service_type, route_name, monkeypatch, shutdown_ros_executor
):
    rclpy.init()
    builder = DeviceBuilder()
    driver = LinkerbotHandNode(device_factory=builder)
    observer = Node("configuration_lifecycle_client")
    executor = MultiThreadedExecutor(num_threads=4)
    entered = threading.Event()
    release = threading.Event()
    deactivating = threading.Event()
    submitted_while_active = []
    tracked_before_deactivation = []
    original_route = getattr(management_module, route_name)
    original_deactivate = driver._deactivate_interfaces

    def paused_route(*args, **kwargs):
        entered.set()
        assert release.wait(5.0), "configuration submission was not released"
        submitted_while_active.append(driver._active)
        return original_route(*args, **kwargs)

    def record_deactivation():
        tracked_before_deactivation.append(driver._interfaces.commands.tracked_count)
        deactivating.set()
        return original_deactivate()

    try:
        assert driver.set_parameters_atomically(
            [Parameter("model", value="O6"), Parameter("protocol", value=protocol)]
        ).successful
        assert driver.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert driver.trigger_activate() == TransitionCallbackReturn.SUCCESS
        # Keep the completed handle until the lifecycle callback observes it.
        driver._interfaces._status_worker.stop(1.0)
        monkeypatch.setattr(management_module, route_name, paused_route)
        monkeypatch.setattr(driver, "_deactivate_interfaces", record_deactivation)
        executor.add_node(driver)
        executor.add_node(observer)
        suffix = f"set_{name}" if service_type is SetRawValues else name
        setter = observer.create_client(service_type, f"/linkerbot_hand/{suffix}")
        lifecycle = observer.create_client(ChangeState, "/linkerbot_hand/change_state")
        assert setter.wait_for_service(timeout_sec=5.0)
        assert lifecycle.wait_for_service(timeout_sec=5.0)
        request = (
            SetRawValues.Request(raw=[0.0] * 6)
            if service_type is SetRawValues
            else SubmitCommand.Request()
        )
        write = setter.call_async(request)
        assert _spin_until(executor, entered.is_set)
        stop = lifecycle.call_async(
            ChangeState.Request(
                transition=Transition(id=Transition.TRANSITION_DEACTIVATE)
            )
        )
        # Keep spinning other groups: a free executor thread must not let the
        # lifecycle transition overtake an admitted command before tracking.
        assert not _spin_until(executor, deactivating.is_set, timeout_s=0.2)
        assert not stop.done()
        release.set()
        assert _spin_until(executor, lambda: write.done() and stop.done())
        assert write.result().accepted and write.result().command_id > 0
        assert stop.result().success
        assert submitted_while_active == [True]
        assert tracked_before_deactivation == [1]
        assert not driver._active
        runtime = builder.latest_runtime
        assert len(runtime.submissions) + len(runtime.operations) == 1

        rejected = setter.call_async(request)
        assert _spin_until(executor, rejected.done)
        assert not rejected.result().accepted
        assert rejected.result().error_code == ErrorCode.DEVICE_NOT_READY.value
        assert len(runtime.submissions) + len(runtime.operations) == 1
    finally:
        release.set()
        shutdown_ros_executor(executor)
        driver.destroy_node()
        observer.destroy_node()
        rclpy.try_shutdown()
