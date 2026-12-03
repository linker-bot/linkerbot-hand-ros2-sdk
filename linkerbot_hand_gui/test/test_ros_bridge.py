"""Real DDS/lifecycle/WebSocket integration in an isolated ROS test domain."""

import asyncio
import time
from dataclasses import replace
from types import SimpleNamespace

import rclpy
from aiohttp.test_utils import TestClient, TestServer
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from linkerbot_hand import get_declared_capabilities
from linkerbot_hand_gui.assets import package_share
from linkerbot_hand_gui.ros_bridge import Binding, RosBridge, RosRuntime
from linkerbot_hand_gui.server import create_app
from linkerbot_hand_gui.store import StateStore
from linkerbot_hand_ros.conversion import capabilities_to_message
from linkerbot_hand_ros.qos import COMMAND_QOS, METADATA_QOS, STATE_QOS, STATUS_QOS
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.lifecycle import LifecycleNode
from rclpy.node import Node
from rclpy.parameter import Parameter

from linkerbot_hand_msgs.msg import (
    HandCapabilities,
    HandCommandStatus,
    HandCommandStatusBatch,
    HandCommandTransition,
    HandJointCommand,
    HandJointState,
    HandTactileField,
    HandTactileSensor,
    HandTactileSensorState,
    SampleMetadata,
)


def test_force_stream_without_endpoint_hash_is_skipped():
    binding = Binding("test", None)
    warnings = []
    bridge = SimpleNamespace(
        force_type_hash="local-hash",
        get_publishers_info_by_topic=lambda topic: [SimpleNamespace()],
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
    )
    RosBridge._refresh_force_streams(bridge, "/hand", binding, {"/hand/state/force_fn"})
    assert binding.incompatible_force_topics == {"force_fn"}
    assert not binding.force_subscriptions
    assert len(warnings) == 1


class TestDriver(LifecycleNode):
    __test__ = False

    def __init__(self, context, namespace, model, side):
        super().__init__(
            "hand", namespace=namespace, context=context, enable_rosout=False
        )
        self.commands = []
        self.generation = 1
        self.sequence = 0
        self.delivery_delay_s = 0.0
        self.capabilities = get_declared_capabilities(model, side=side)
        self.capabilities = replace(
            self.capabilities,
            identity=replace(self.capabilities.identity, verified=True),
        )
        self.cap = capabilities_to_message(self.capabilities)
        self.metadata = self.create_publisher(
            HandCapabilities, "~/capabilities", METADATA_QOS
        )
        self.angles = self.create_publisher(HandJointState, "~/state/angles", STATE_QOS)
        self.tactile = self.create_publisher(
            HandTactileSensorState, "~/state/tactile_sensors", STATE_QOS
        )
        self.status = self.create_publisher(
            HandCommandStatusBatch, "~/command/status", STATUS_QOS
        )
        self.subscription = self.create_subscription(
            HandJointCommand, "~/command/angles", self.command, COMMAND_QOS
        )
        self.timer = self.create_timer(0.02, self.publish)
        if model == "l6":
            self.declare_parameter("transport_json", "")
            self.declare_parameter("discovered_backend", "socketcan")
            self.declare_parameter("discovered_channel", "can1")
        else:
            self.declare_parameter(
                "transport_json", '{"backend":"socketcan","channel":"test-only"}'
            )
        self.declare_parameter("protocol", "hop" if model == "o30" else "")
        self.declare_parameter("angles_hz", 50.0)
        self.declare_parameter("force_hz", 30.0)
        for name in ("fn", "fns", "ft", "fts", "fd", "fds", "px"):
            self.declare_parameter(f"force_{name}_hz", 0.0)
        self.trigger_configure()
        self.trigger_activate()
        self.metadata.publish(self.cap)

    def command(self, message):
        self.commands.append(message)
        self.status.publish(
            HandCommandStatusBatch(
                statuses=[
                    HandCommandStatus(
                        client_id=message.client_id,
                        user_sequence=message.user_sequence,
                        command_id=len(self.commands),
                        stage=HandCommandStatus.STAGE_DISPATCHED,
                        sent_frames=1,
                        transitions=[
                            HandCommandTransition(stage=1, sent_frames=0),
                            HandCommandTransition(stage=2, sent_frames=1),
                        ],
                    )
                ]
            )
        )

    def publish(self):
        self.sequence += 1
        meta = SampleMetadata(
            collected_at=(
                self.get_clock().now() - Duration(seconds=self.delivery_delay_s)
            ).to_msg(),
            sequence=self.sequence,
            age_s=0.0,
            valid=True,
            stale=False,
            connection_generation=self.generation,
            origin=SampleMetadata.ORIGIN_DEVICE_RESPONSE,
            within_declared_range=True,
        )
        self.angles.publish(
            HandJointState(
                joint_names=[joint.name for joint in self.capabilities.joints],
                raw=[
                    float(joint.raw_angle_range.maximum)
                    for joint in self.capabilities.joints
                ],
                percent=[100.0] * len(self.capabilities.joints),
                percent_valid=[True] * len(self.capabilities.joints),
                meta=meta,
            )
        )
        if self.cap.identity.model == "O30":
            self.tactile.publish(
                HandTactileSensorState(
                    meta=meta,
                    sensors=[
                        HandTactileSensor(
                            finger_name="index",
                            available=True,
                            sensor_type="TASHAN_GATHER",
                            descriptor="Fn_F32_1;Ft_F32_1;Fd_U16_1;Px_U32_1",
                            fields=[
                                HandTactileField(
                                    semantic=semantic,
                                    data_type="F32",
                                    element_count=1,
                                    component_count=1,
                                    values=[0.0],
                                )
                                for semantic in ("fn", "ft", "fd", "px")
                            ],
                        )
                    ],
                )
            )


async def wait_for(predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.02)
    raise AssertionError("ROS condition timed out")


async def next_message(ws, predicate):
    async def consume():
        while True:
            message = await ws.receive_json()
            if predicate(message):
                return message

    return await asyncio.wait_for(consume(), timeout=8.0)


async def test_ros_graph_websocket_command_tactile_and_cleanup(monkeypatch):
    context = Context()
    rclpy.init(args=[], context=context)
    store = StateStore()
    runtime = RosRuntime(store, context)
    probe = Node("web_test_probe", context=context, enable_rosout=False)
    runtime.executor.add_node(probe)
    drivers = []
    runtime.start()
    try:
        # A foreign domain must not contain application drivers or another test.
        allowed = {
            ("web_test_probe", "/"),
            ("linkerbot_hand_gui", "/"),
        }
        # DDS may retain endpoints briefly after preceding subprocess tests.
        # Never create test drivers until that graph has become isolated.
        await asyncio.sleep(1.0)
        await wait_for(lambda: set(probe.get_node_names_and_namespaces()) <= allowed)
        drivers = [
            TestDriver(context, "/web_left", "l6", "left"),
            TestDriver(context, "/web_right", "o30", "right"),
        ]
        for driver in drivers:
            runtime.executor.add_node(driver)
        await wait_for(
            lambda: (
                len(store.snapshot("observer")) == 2
                and all(device["ready"] for device in store.snapshot("observer"))
            )
        )
        for binding in runtime.node.bindings.values():
            assert binding.client._raw_publishers == {}
            assert binding.client._wait_timer is None
            for suffix in ("capabilities", "command/status"):
                topic = f"{binding.client.driver_name}/{suffix}"
                assert (
                    sum(sub.topic_name == topic for sub in runtime.node.subscriptions)
                    == 1
                )
        binding = runtime.node.bindings["/web_left/hand"]
        await wait_for(
            lambda: store.devices["/web_left/hand"].connection.get(
                "polling_configurable"
            )
        )
        rates = await asyncio.to_thread(binding.client.set_polling, False, False)
        assert rates["angles_hz"] == rates["force_hz"] == 0
        assert all(
            drivers[0].get_parameter(name).value == 0
            for name in rates
            if name.startswith("force")
            and name.endswith("_hz")
            and name != "force_resume_hz"
        )
        rates = await asyncio.to_thread(binding.client.set_polling, True, True)
        assert rates["angles_hz"] == 50
        assert rates["force_hz"] == 30
        # Another ROS client replaces the force configuration, explicitly disabling
        # a formerly enabled field. Toggling angles must not resurrect that field.
        drivers[0].set_parameters_atomically(
            [
                Parameter("force_hz", value=0.0),
                Parameter("force_fn_hz", value=12.0),
            ]
        )
        rates = await asyncio.to_thread(binding.client.set_polling, False, True)
        assert rates["force_hz"] == 0 and rates["force_fn_hz"] == 12
        drivers[0].set_parameters_atomically(
            [
                Parameter("force_fn_hz", value=0.0),
                Parameter("force_hz", value=17.0),
            ]
        )
        rates = await asyncio.to_thread(binding.client.set_polling, True, False)
        assert rates["force_hz"] == rates["force_fn_hz"] == 0
        rates = await asyncio.to_thread(binding.client.set_polling, True, True)
        assert rates["force_hz"] == 17 and rates["force_fn_hz"] == 0
        drivers[0].set_parameters_atomically([Parameter("force_hz", value=30.0)])
        rates = await asyncio.to_thread(
            binding.client.set_polling, True, True, angles_hz=40.0, force_hz=20.0
        )
        assert rates["angles_hz"] == 40 and rates["force_hz"] == 20
        assert drivers[0].get_parameter("angles_hz").value == 40
        assert drivers[0].get_parameter("force_hz").value == 20
        await asyncio.to_thread(
            binding.client.set_polling, True, True, angles_hz=50.0, force_hz=30.0
        )
        diagnostics = drivers[0].create_publisher(
            DiagnosticArray, "/diagnostics", STATE_QOS
        )
        diagnostic_message = DiagnosticArray(
            status=[
                DiagnosticStatus(
                    name="/web_left/hand: hand_driver",
                    values=[KeyValue(key="transport_tx_frames", value="42")],
                )
            ]
        )
        for _ in range(30):
            diagnostics.publish(diagnostic_message)
            await asyncio.sleep(0.05)
            if store.devices["/web_left/hand"].diagnostics:
                break
        assert (
            store.devices["/web_left/hand"].diagnostics["values"]["transport_tx_frames"]
            == "42"
        )
        assert all(not driver.commands for driver in drivers)
        # A source reporting age=0 must not hide delivery delay on the ROS clock.
        drivers[0].delivery_delay_s = 3.0
        await wait_for(
            lambda: store.snapshot("observer")[0]["streams"]["angles"]["age_s"] >= 3.0
        )
        assert not store.snapshot("observer")[0]["ready"]
        assert store.snapshot("observer")[1]["ready"]
        drivers[0].delivery_delay_s = 0.0
        await wait_for(lambda: all(d["ready"] for d in store.snapshot("observer")))
        await wait_for(
            lambda: all(
                device["connection"].get("angles_hz") == 50.0
                and device["connection"].get("force_hz") == 30.0
                for device in store.snapshot("observer")
            )
        )
        async with TestClient(
            TestServer(
                create_app(store, package_share(), model_dir=package_share() / "models")
            )
        ) as client:
            ws = await client.ws_connect(
                "/ws", headers={"Origin": str(client.make_url("/").origin())}
            )
            hello = await next_message(ws, lambda value: value["type"] == "hello")
            state = await next_message(
                ws,
                lambda value: value["type"] == "state" and len(value["devices"]) == 2,
            )
            left = next(
                device
                for device in state["devices"]
                if device["capabilities"]["identity"]["model"] == "L6"
            )
            assert not left["model"]["available"]
            assert left["connection"]["transport"] == {
                "backend": "socketcan",
                "channel": "can1",
            }
            other = next(d for d in state["devices"] if d["id"] != left["id"])
            assert other["connection"]["transport"]["channel"] == "test-only"
            assert left["id"] == "/web_left/hand"
            assert isinstance(left["generation"], str)
            await wait_for(
                lambda: "tactile_sensors" in store.devices["/web_right/hand"].samples
            )
            right = store.snapshot("observer")[1]
            sensors = right["streams"]["tactile_sensors"]["data"]["sensors"]
            assert [field["semantic"] for field in sensors[0]["fields"]] == [
                "fn",
                "ft",
                "fd",
                "px",
            ]
            assert sensors[0]["fields"][0]["values"] == [0.0]
            assert all(not driver.commands for driver in drivers)
            await ws.send_json(
                {
                    "nonce": hello["nonce"],
                    "request_id": 1,
                    "device": left["id"],
                    "epoch": left["epoch"],
                    "generation": left["generation"],
                    "action": "angle",
                    "index": 2,
                    "value": 123,
                }
            )
            result = await next_message(ws, lambda value: value["type"] == "result")
            assert result["ok"], result
            await wait_for(lambda: len(drivers[0].commands) == 1)
            assert list(drivers[0].commands[0].values) == [255, 255, 123, 255, 255, 255]
            assert not drivers[1].commands
            await next_message(
                ws,
                lambda value: (
                    value["type"] == "state"
                    and any(d["statuses"] for d in value["devices"])
                ),
            )
            assert [s["stage"] for s in store.devices[left["id"]].statuses] == [1, 2]
            # The graph can temporarily lose a publisher without changing its
            # GID. Old browser requests must still lose their epoch/lease.
            old_epoch = left["epoch"]
            topics = runtime.node.get_topic_names_and_types
            monkeypatch.setattr(
                runtime.node,
                "get_topic_names_and_types",
                lambda: [
                    (name, kinds)
                    for name, kinds in topics()
                    if name != f"{left['id']}/capabilities"
                ],
            )
            await wait_for(lambda: not store.devices[left["id"]].present)
            absent_epoch = store.devices[left["id"]].epoch
            assert absent_epoch != old_epoch
            assert store.devices[left["id"]].target is None
            monkeypatch.setattr(runtime.node, "get_topic_names_and_types", topics)
            await wait_for(lambda: all(d["ready"] for d in store.snapshot("observer")))
            assert store.devices[left["id"]].epoch == absent_epoch
            with store.lock:
                assert store.devices[left["id"]].owner is None
            await ws.send_json(
                {
                    "nonce": hello["nonce"],
                    "request_id": 2,
                    "device": left["id"],
                    "epoch": old_epoch,
                    "generation": left["generation"],
                    "action": "angle",
                    "index": 2,
                    "value": 124,
                }
            )
            result = await next_message(ws, lambda value: value["type"] == "result")
            assert not result["ok"]
            assert len(drivers[0].commands) == 1
            old_epoch = absent_epoch
            drivers[0].generation = 2
            await wait_for(lambda: store.devices[left["id"]].epoch != old_epoch)
            await ws.send_json(
                {
                    "nonce": hello["nonce"],
                    "request_id": 3,
                    "device": left["id"],
                    "epoch": old_epoch,
                    "generation": left["generation"],
                    "action": "angle",
                    "index": 2,
                    "value": 124,
                }
            )
            result = await next_message(ws, lambda value: value["type"] == "result")
            assert not result["ok"]
            assert len(drivers[0].commands) == 1
            await ws.close()
            await wait_for(lambda: not store.sessions)
    finally:
        runtime.executor.shutdown(timeout_sec=5)
        runtime.thread.join(timeout=5)
        for driver in drivers:
            driver.trigger_deactivate()
            driver.trigger_cleanup()
            driver.destroy_node()
        probe.destroy_node()
        runtime.node.close()
        context.try_shutdown()
    assert not runtime.thread.is_alive()
    assert not store.devices


async def test_power_services_correlate_early_ack_without_motion():
    from linkerbot_hand_msgs.srv import SubmitCommand

    context = Context()
    rclpy.init(args=[], context=context)
    store = StateStore()
    runtime = RosRuntime(store, context)
    driver = TestDriver(context, "/power_test", "l30", None)
    calls = []
    services = []

    def operation(action, request, response):
        command_id = 100 + len(calls)
        calls.append(action)
        # ACK may reach the gateway before the service response.
        driver.status.publish(
            HandCommandStatusBatch(
                statuses=[
                    HandCommandStatus(
                        client_id=0,
                        user_sequence=0,
                        command_id=command_id,
                        stage=3,
                        sent_frames=1,
                    )
                ]
            )
        )
        response.accepted = True
        response.command_id = command_id
        return response

    for action in ("enable", "disable"):
        services.append(
            driver.create_service(
                SubmitCommand,
                f"~/{action}",
                lambda req, res, a=action: operation(a, req, res),
            )
        )
    runtime.executor.add_node(driver)
    runtime.start()
    try:
        await wait_for(
            lambda: (
                "/power_test/hand" in store.devices
                and store.devices["/power_test/hand"].capabilities is not None
            )
        )
        await wait_for(
            lambda: (
                len(runtime.node.bindings["/power_test/hand"].operation_clients) == 2
            )
        )
        device = store.devices["/power_test/hand"]
        session = store.open_session()
        for index, action in enumerate(("disable", "enable"), 1):
            result = await asyncio.to_thread(
                store.operate,
                session,
                {
                    "request_id": index,
                    "device": device.name,
                    "epoch": device.epoch,
                    "action": action,
                },
            )
            await wait_for(
                lambda result=result: any(
                    s["user_sequence"] == result["user_sequence"] and s["stage"] == 3
                    for s in device.statuses
                )
            )
        assert calls == ["disable", "enable"]
        assert not driver.commands
        assert device.paused
        assert not runtime.node.bindings[device.name].operation_ids
    finally:
        runtime.executor.shutdown(timeout_sec=5)
        runtime.thread.join(timeout=5)
        for service in services:
            driver.destroy_service(service)
        driver.trigger_deactivate()
        driver.trigger_cleanup()
        driver.destroy_node()
        runtime.node.close()
        context.try_shutdown()
