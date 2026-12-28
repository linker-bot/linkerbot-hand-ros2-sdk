"""Real DDS/lifecycle/WebSocket integration in an isolated ROS test domain."""

import asyncio
import os
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest
import rclpy
from aiohttp.test_utils import TestClient, TestServer
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_gui.assets import package_share
from linkerbot_hand_gui.ros_bridge import Binding, RosBridge, RosRuntime
from linkerbot_hand_gui.server import create_app
from linkerbot_hand_gui.store import StateStore
from linkerbot_hand_ros.conversion import device_description_to_message
from linkerbot_hand_ros.qos import COMMAND_QOS, METADATA_QOS, STATE_QOS, STATUS_QOS
from rclpy.context import Context
from rclpy.duration import Duration
from rclpy.lifecycle import LifecycleNode
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Header

from linkerbot_hand_msgs.msg import (
    ForceSensorValue,
    HandCommandStatus,
    HandCommandStatusBatch,
    HandCommandTransition,
    HandDeviceDescription,
    HandForceField,
    HandJointCommand,
    HandJointState,
    TactileFieldLayout,
    TactileSensorLayout,
)


@pytest.mark.parametrize(
    "revision,endpoint_hash,local_hash,compatible",
    [
        ("2.0", None, None, True),
        ("2.0", None, "local-hash", True),
        ("1.5", None, None, False),
        (None, None, None, False),
        ("2.0", "local-hash", "local-hash", True),
        ("2.0", "other-hash", "local-hash", False),
        ("2.0", "local-hash", None, False),
    ],
)
@pytest.mark.parametrize("field", ["fn", "x", "y", "z"])
def test_force_stream_validates_hash_or_humble_capability_revision(
    field, revision, endpoint_hash, local_hash, compatible
):
    binding = Binding("test", None)
    store = StateStore()
    device = store.add("/hand", None)
    device.description = {"joints": [{"name": "thumb"}]} if revision == "2.0" else {}
    endpoint = SimpleNamespace(
        node_namespace="/",
        node_name="hand",
        topic_type="linkerbot_hand_msgs/msg/HandForceField",
        endpoint_gid=b"driver",
    )
    if endpoint_hash is not None:
        endpoint.topic_type_hash = endpoint_hash
    warnings = []
    destroyed = []
    bridge = SimpleNamespace(
        store=store,
        force_type_hashes={"HandForceField": local_hash},
        get_publishers_info_by_topic=lambda topic: [endpoint],
        create_subscription=lambda *args: object(),
        destroy_subscription=destroyed.append,
        _receiver=lambda *args: None,
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
    )
    RosBridge._refresh_force_streams(
        bridge, "/hand", binding, {f"/hand/state/force_{field}"}
    )
    assert bool(binding.force_subscriptions) is compatible
    assert binding.incompatible_force_topics == (
        set() if compatible else {f"force_{field}"}
    )
    assert len(warnings) == (0 if compatible else 1)
    subscriptions = binding.force_subscriptions.copy()
    RosBridge._refresh_force_streams(
        bridge, "/hand", binding, {f"/hand/state/force_{field}"}
    )
    assert binding.force_subscriptions == subscriptions
    RosBridge._refresh_force_streams(bridge, "/hand", binding, {})
    assert not binding.force_subscriptions
    assert destroyed == list(subscriptions.values())


@pytest.mark.parametrize("change", ["foreign", "duplicate", "replacement", "removed"])
def test_force_samples_belong_to_one_current_publisher(change):
    store = StateStore()
    device = store.add("/hand", None)
    device.description = {"connection_generation": "2", "joints": [{"name": "thumb"}]}
    binding = Binding("test", None)
    binding.state_source_floor = 100
    endpoint = SimpleNamespace(
        node_namespace="/",
        node_name="hand",
        topic_type="linkerbot_hand_msgs/msg/HandForceField",
        endpoint_gid=b"driver",
    )
    publishers = [endpoint]
    graph = {"/hand/state/force_fn"}
    bridge = SimpleNamespace(
        bindings={"/hand": binding},
        store=store,
        force_type_hashes={},
        get_publishers_info_by_topic=lambda topic: publishers,
        create_subscription=lambda kind, topic, callback, qos: callback,
        destroy_subscription=lambda subscription: None,
        get_logger=lambda: SimpleNamespace(warning=lambda text: None),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0)),
    )
    bridge._receiver = lambda *args: RosBridge._receiver(bridge, *args)
    RosBridge._refresh_force_streams(bridge, "/hand", binding, graph)
    receive = binding.force_subscriptions["force_fn"]
    receive(HandForceField(), {"source_timestamp": 101, "publisher_gid": b"driver"})
    first = device.samples["force_fn"]
    if change == "foreign":
        receive(HandForceField(), {"source_timestamp": 102, "publisher_gid": b"other"})
        assert device.samples["force_fn"] is first
        return
    if change == "duplicate":
        publishers.append(
            SimpleNamespace(**{**vars(endpoint), "endpoint_gid": b"other"})
        )
    elif change == "replacement":
        endpoint.endpoint_gid = b"other"
    else:
        publishers.clear()
    RosBridge._refresh_force_streams(bridge, "/hand", binding, graph)
    assert ("force_fn" in binding.force_subscriptions) == (change == "replacement")
    receive(HandForceField(), {"source_timestamp": 103, "publisher_gid": b"driver"})
    assert "force_fn" not in device.samples
    if change == "replacement":
        receive(HandForceField(), {"source_timestamp": 104, "publisher_gid": b"other"})
        assert device.samples["force_fn"] is not first


@pytest.mark.parametrize(
    "overrides",
    [{"node_name": "other"}, {"topic_type": "other/msg/HandForceField"}],
)
def test_humble_force_stream_rejects_other_owner_or_message_type(overrides):
    binding = Binding("test", None)
    store = StateStore()
    store.add("/hand", None).description = {"joints": [{"name": "thumb"}]}
    endpoint = SimpleNamespace(
        **{
            "node_namespace": "/",
            "node_name": "hand",
            "topic_type": "linkerbot_hand_msgs/msg/HandForceField",
            **overrides,
        }
    )
    warnings = []
    bridge = SimpleNamespace(
        store=store,
        force_type_hashes={},
        get_publishers_info_by_topic=lambda topic: [endpoint],
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
    )
    RosBridge._refresh_force_streams(bridge, "/hand", binding, {"/hand/state/force_fn"})
    assert not binding.force_subscriptions
    assert binding.incompatible_force_topics == {"force_fn"}
    assert len(warnings) == 1


def test_temporary_graph_absence_preserves_identity_only_for_the_same_publisher():
    store = StateStore()
    client = SimpleNamespace(is_ready=lambda: True)
    device = store.add("/hand", client)
    store.description(device.name, {"connection_generation": "1"})
    meta = {
        "sequence": "1",
        "connection_generation": "1",
        "collected_at": {"sec": 100, "nanosec": 0},
    }
    info = {"serial_number": "actual-device", "meta": meta}
    store.update(device.name, "device_info", info)
    store.update(device.name, "angles", {"raw": [1], "meta": meta})
    epoch = device.epoch
    binding = Binding(b"original".hex(), client)
    topics = []
    endpoint = SimpleNamespace(
        node_namespace="/",
        node_name="hand",
        endpoint_gid=b"original",
        topic_type="linkerbot_hand_msgs/msg/HandDeviceDescription",
    )
    bridge = SimpleNamespace(
        store=store,
        bindings={device.name: binding},
        get_topic_names_and_types=lambda: topics,
        get_publishers_info_by_topic=lambda _: [endpoint],
        _read_parameters=lambda *_: None,
        _refresh_identity=lambda *_: None,
        _refresh_initial_angles=lambda *_: None,
        _refresh_interfaces=lambda *_: None,
        _expire_operations=lambda *_: None,
        _refresh_force_streams=lambda *_: None,
    )

    def remove(root):
        bridge.bindings.pop(root)
        store.remove(root)

    def add(root, signature):
        store.add(root, client)
        bridge.bindings[root] = Binding(signature, client)

    bridge._remove, bridge._add = remove, add
    RosBridge.refresh_graph(bridge)
    assert not device.present and device.epoch != epoch
    assert set(device.samples) == {"device_info"}
    assert store.snapshot("observer")[0]["device_info"] == info

    topics.append(
        (
            "/hand/_internal/description",
            ["linkerbot_hand_msgs/msg/HandDeviceDescription"],
        )
    )
    RosBridge.refresh_graph(bridge)
    assert device.present
    assert bridge.bindings[device.name] is binding
    assert store.snapshot("observer")[0]["device_info"] == info

    endpoint.endpoint_gid = b"replacement"
    RosBridge.refresh_graph(bridge)
    assert store.devices[device.name] is not device
    assert store.snapshot("observer")[0]["device_info"] is None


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
        self.description = get_declared_capabilities(model, side=side)
        self.description = replace(
            self.description,
            identity=replace(self.description.identity, verified=True),
        )
        self.cap = device_description_to_message(
            self.description, connection_generation=self.generation
        )
        self.cap.sensors = [
            TactileSensorLayout(
                sensor_name="index",
                fields=[
                    TactileFieldLayout(
                        semantic=name,
                        unit="N" if name in ("fn", "ft") else "",
                        encoding="F32",
                        element_count=1,
                        component_count=1,
                    )
                    for name in ("fn", "ft", "fd", "px")
                ],
            )
        ]
        self.metadata = self.create_publisher(
            HandDeviceDescription, "~/_internal/description", METADATA_QOS
        )
        self.angles = self.create_publisher(HandJointState, "~/state/angles", STATE_QOS)
        self.tactile = {
            name: self.create_publisher(
                HandForceField, f"~/state/force_{name}", STATE_QOS
            )
            for name in ("fn", "ft", "fd", "px")
        }
        self.status = self.create_publisher(
            HandCommandStatusBatch, "~/command/status", STATUS_QOS
        )
        self.subscription = self.create_subscription(
            HandJointCommand, "~/command/angles", self.command, COMMAND_QOS
        )
        if model == "o30":
            self.declare_parameter("angle_echo_test", False)
            self.declare_parameter("angle_echo_renew", "")
            self.declare_parameter("command_rate_hz", 250.0)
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
        stamp = (
            self.get_clock().now() - Duration(seconds=self.delivery_delay_s)
        ).to_msg()
        self.angles.publish(
            HandJointState(
                raw=[
                    float(joint.raw_angle_range.maximum)
                    for joint in self.description.joints
                ],
                header=Header(stamp=stamp),
            )
        )
        if self.cap.model == "O30":
            for name, publisher in self.tactile.items():
                publisher.publish(
                    HandForceField(
                        header=Header(stamp=stamp),
                        units=["N" if name in {"fn", "ft"} else ""],
                        sensors=[ForceSensorValue(raw=[0.0])],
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


@pytest.mark.parametrize(
    "endpoint_hashes", [True, False], ids=["jazzy", "humble-graph"]
)
async def test_ros_graph_websocket_command_tactile_and_cleanup(
    monkeypatch, endpoint_hashes
):
    domain = int(os.environ.get("ROS_DOMAIN_ID", "219")) + int(not endpoint_hashes)
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    context = Context()
    rclpy.init(args=[], context=context)
    store = StateStore()
    runtime = RosRuntime(store, context)
    if not endpoint_hashes:
        runtime.node.force_type_hashes.clear()
        original_endpoints = runtime.node.get_publishers_info_by_topic

        def endpoints_without_hash(topic):
            return [
                SimpleNamespace(
                    node_namespace=endpoint.node_namespace,
                    node_name=endpoint.node_name,
                    topic_type=endpoint.topic_type,
                    endpoint_gid=endpoint.endpoint_gid,
                )
                for endpoint in original_endpoints(topic)
            ]

        monkeypatch.setattr(
            runtime.node, "get_publishers_info_by_topic", endpoints_without_hash
        )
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
            assert "speeds" in binding.client._raw_publishers
            assert "stall_detection_times" not in binding.client._raw_publishers
            assert binding.client._wait_timer is None
            for suffix in ("_internal/description", "command/status"):
                topic = f"{binding.client.driver_name}/{suffix}"
                assert (
                    sum(sub.topic_name == topic for sub in runtime.node.subscriptions)
                    == 1
                )
        right_binding = runtime.node.bindings["/web_right/hand"]
        await wait_for(
            lambda: store.devices["/web_right/hand"].connection.get(
                "angle_echo_configurable"
            )
        )
        await asyncio.to_thread(right_binding.client.set_angle_echo, True, "lease")
        assert drivers[1].get_parameter("angle_echo_test").value is True
        assert drivers[1].get_parameter("angle_echo_renew").value == "lease"
        await asyncio.to_thread(right_binding.client.set_angle_echo, False, "lease")
        await asyncio.to_thread(right_binding.client.set_angle_echo, None, "lease")
        assert drivers[1].get_parameter("angle_echo_test").value is False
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
                if device["description"]["model"] == "L6"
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
                lambda: "force_fn" in store.devices["/web_right/hand"].samples
            )
            right = store.snapshot("observer")[1]
            assert "tactile_sensors" not in right["streams"]
            assert right["streams"]["force_fn"]["data"]["sensors"][0]["raw"] == [0.0]
            force_data = right["streams"]["force_fn"]["data"]
            assert set(force_data) == {
                "header",
                "rows",
                "cols",
                "units",
                "layout",
                "fields",
                "sensors",
                "meta",
            }
            assert force_data["meta"]["collected_at"] == force_data["header"]["stamp"]
            assert force_data["units"] == ["N"]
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
                    if name != f"{left['id']}/_internal/description"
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
            drivers[0].cap.connection_generation = 2
            drivers[0].metadata.publish(drivers[0].cap)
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
            current = store.devices[left["id"]]
            await ws.send_json(
                {
                    "nonce": hello["nonce"],
                    "request_id": 4,
                    "device": current.name,
                    "epoch": current.epoch,
                    "generation": current.generation,
                    "action": "polling",
                    "angles_enabled": True,
                    "force_enabled": True,
                    "angles_hz": 1600.0,
                    "force_hz": 1200.0,
                }
            )
            result = await next_message(ws, lambda value: value["type"] == "result")
            assert result["ok"], result
            assert drivers[0].get_parameter("angles_hz").value == 1600.0
            assert drivers[0].get_parameter("force_hz").value == 1200.0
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
                and store.devices["/power_test/hand"].description is not None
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


async def test_foreign_publishers_invalidate_feedback_and_acknowledgements():
    from linkerbot_hand_msgs.srv import GetDeviceInfo, SubmitCommand

    context = Context()
    rclpy.init(args=[], context=context)
    store = StateStore()
    runtime = RosRuntime(store, context)
    driver = TestDriver(context, "/web_owners", "l6", "right")
    root = driver.get_fully_qualified_name()
    driver.create_service(SubmitCommand, "~/clear_faults", lambda req, res: res)
    other = Node("web_replay", context=context, enable_rosout=False)
    identity_requests = []

    def foreign_identity(request, response):
        identity_requests.append(request)
        return identity_reply("unrelated")

    other.create_service(GetDeviceInfo, f"{root}/get_device_info", foreign_identity)
    runtime.executor.add_node(driver)
    runtime.executor.add_node(other)
    runtime.start()
    try:
        await wait_for(
            lambda: root in store.devices and store.snapshot("observer")[0]["ready"]
        )
        device = store.devices[root]
        await wait_for(lambda: "clear_faults" in device.interfaces.get("services", ()))
        epoch = device.epoch
        angles = other.create_publisher(
            HandJointState, f"{root}/state/angles", STATE_QOS
        )
        status = other.create_publisher(
            HandCommandStatusBatch, f"{root}/command/status", STATUS_QOS
        )
        await wait_for(lambda: device.epoch != epoch and not device.client.is_ready())
        await wait_for(lambda: "services" in device.interfaces)
        assert "angles" not in device.samples and not device.history
        assert "angles" not in device.interfaces["topics"]
        assert "clear_faults" not in device.interfaces["services"]
        assert "get_device_info" not in device.interfaces["services"]
        assert "device_info" not in device.samples and not identity_requests
        other.destroy_publisher(angles)
        other.destroy_publisher(status)
        await wait_for(lambda: store.snapshot("observer")[0]["ready"])
        assert "clear_faults" in device.interfaces["services"]
        assert not identity_requests
    finally:
        runtime.executor.shutdown(timeout_sec=5)
        runtime.thread.join(timeout=5)
        other.destroy_node()
        driver.trigger_deactivate()
        driver.trigger_cleanup()
        driver.destroy_node()
        runtime.node.close()
        context.try_shutdown()


@pytest.mark.parametrize("model", ["O30", "A30", "O6B"])
async def test_first_sensor_query_preserves_the_web_session(model):
    from linkerbot_hand import SUPPORTED_MODELS

    from linkerbot_hand_msgs.msg import SensorInfo
    from linkerbot_hand_msgs.srv import GetSensorInfo

    if model not in SUPPORTED_MODELS:
        pytest.skip(f"{model} SDK required")
    context = Context()
    rclpy.init(args=[], context=context)
    store = StateStore()
    runtime = RosRuntime(store, context)
    # DDS may still advertise the previous model's endpoints during teardown.
    driver = TestDriver(
        context, f"/web_sensors_{model.lower()}", model.lower(), "right"
    )
    root = driver.get_fully_qualified_name()
    driver.cap.sensors = []
    driver.metadata.publish(driver.cap)
    calls = []

    def sensors(request, response):
        calls.append("get_sensor_info")
        driver.cap.tactile_state = "available"
        driver.cap.sensors = [
            TactileSensorLayout(sensor_name="thumb", sensor_type="TSSP_JZG")
        ]
        driver.metadata.publish(driver.cap)
        response.success = True
        response.sensors = [SensorInfo(sensor_name="thumb", sensor_type="TSSP_JZG")]
        return response

    driver.create_service(GetSensorInfo, "~/get_sensor_info", sensors)
    runtime.executor.add_node(driver)
    runtime.start()
    session = store.open_session()
    try:
        await wait_for(
            lambda: (
                root in store.devices
                and "get_sensor_info"
                in store.devices[root].interfaces.get("services", ())
                and store.devices[root].generation
            )
        )
        device = store.devices[root]
        request = {
            "device": root,
            "epoch": device.epoch,
            "generation": device.generation,
            "action": "service",
        }
        assert device.description["tactile_state"] == "undiscovered" and not calls
        info = await asyncio.to_thread(
            store.operate, session, dict(request, request_id=1, name="get_sensor_info")
        )
        await wait_for(lambda: device.description["tactile_state"] == "available")
        assert info["response"]["sensors"][0]["sensor_type"] == "TSSP_JZG"
        assert calls == ["get_sensor_info"] and device.epoch == request["epoch"]
        assert not driver.commands
    finally:
        store.close_session(session)
        runtime.executor.shutdown(timeout_sec=5)
        runtime.thread.join(timeout=5)
        driver.trigger_deactivate()
        driver.trigger_cleanup()
        driver.destroy_node()
        runtime.node.close()
        context.try_shutdown()


async def test_driver_service_catalog_and_acknowledged_force_target():
    from sensor_msgs.msg import JointState

    from linkerbot_hand_msgs.msg import (
        HandDeviceInfo,
        HandFaultState,
        HandRawCommand,
        HandStallProtectionState,
    )
    from linkerbot_hand_msgs.srv import (
        ForceSetAngles,
        GetDeviceInfo,
        GetRawValues,
        SetRawValues,
        SubmitCommand,
    )

    context = Context()
    rclpy.init(args=[], context=context)
    store = StateStore()
    runtime = RosRuntime(store, context)
    driver = TestDriver(context, "/web_services", "o30", "right")
    root = driver.get_fully_qualified_name()
    version = ["0.0.3"]
    calls = []

    def identity(request, response):
        response.success = True
        response.info = HandDeviceInfo(model="O30", protocol_version=version[0])
        return response

    def read(request, response):
        assert request.timeout_s > 0
        response.success = True
        response.raw = [7.0] * 20
        return response

    def write(request, response):
        calls.append(request)
        response.accepted = True
        response.command_id = 2**60 + len(calls)
        driver.status.publish(
            HandCommandStatusBatch(
                statuses=[
                    HandCommandStatus(
                        command_id=response.command_id,
                        user_sequence=getattr(request, "user_sequence", 0),
                        stage=3,
                        ack_support=1,
                    )
                ]
            )
        )
        return response

    for kind, name, callback in (
        (GetDeviceInfo, "get_device_info", identity),
        (GetRawValues, "get_configured_speeds", read),
        (SetRawValues, "set_stall_detection_times", write),
        (ForceSetAngles, "force_set_angles", write),
        (SubmitCommand, "clear_faults", write),
        (GetRawValues, "get_arbitrary_setting", read),
        (GetRawValues, "set_stall_hold_currents", read),
    ):
        driver.create_service(kind, f"~/{name}", callback)
    driver.create_subscription(
        HandRawCommand, "~/command/speeds", driver.command, COMMAND_QOS
    )
    streams = {
        "joint_states": driver.create_publisher(
            JointState, "~/joint_states", STATE_QOS
        ),
        "faults": driver.create_publisher(HandFaultState, "~/state/faults", STATE_QOS),
        "stall_protection": driver.create_publisher(
            HandStallProtectionState, "~/state/stall_protection", METADATA_QOS
        ),
    }
    runtime.executor.add_node(driver)
    runtime.start()
    try:
        await wait_for(
            lambda: (
                root in store.devices and "device_info" in store.devices[root].samples
            )
        )
        device = store.devices[root]
        await wait_for(
            lambda: "set_stall_detection_times" in device.interfaces.get("services", [])
        )
        assert "force_set_angles" not in device.interfaces["services"]
        assert "clear_faults" not in device.interfaces["services"]
        assert "get_arbitrary_setting" not in device.interfaces["services"]
        assert "set_stall_hold_currents" not in device.interfaces["services"]
        assert set(device.interfaces["writers"]) == {"speeds", "stall_detection_times"}
        assert len(device.interfaces["channels"]["configured_speeds"]) == 20
        with pytest.raises(ValueError):
            device.client.request_service("get_arbitrary_setting")
        version[0] = "0.0.4"
        await asyncio.to_thread(device.client.request_service, "get_device_info")
        await wait_for(lambda: "force_set_angles" in device.interfaces["services"])
        assert "clear_faults" in device.interfaces["services"]
        assert set(streams) <= set(device.interfaces["topics"])
        for publisher in streams.values():
            publisher.publish(
                publisher.msg_type(
                    header=Header(stamp=driver.get_clock().now().to_msg())
                )
            )
        await wait_for(lambda: set(streams) <= set(device.samples))
        result = await asyncio.to_thread(
            device.client.request_service, "get_configured_speeds"
        )
        assert result["raw"] == [7] * 20
        written = await asyncio.to_thread(
            device.client.request_service, "set_stall_detection_times", [20] * 20
        )
        assert written["command_id"] == str(2**60 + 1)
        assert written["user_sequence"] == str(calls[0].user_sequence)
        cleared = await asyncio.to_thread(device.client.request_service, "clear_faults")
        assert cleared["command_id"] == str(2**60 + 2)
        assert isinstance(calls[1], SubmitCommand.Request)
        publication = await asyncio.to_thread(device.client.force_set_angles, [21] * 20)
        assert len(calls) == 3 and not driver.commands
        assert calls[2].user_sequence == publication.user_sequence
        assert calls[2].representation == ForceSetAngles.Request.REPRESENTATION_RAW
        assert list(calls[2].values) == [21] * 20
        assert device.statuses[-1]["stage"] == 3
        assert device.statuses[-1]["user_sequence"] == str(publication.user_sequence)
        device.client.set_speeds([22] * 20)
        await wait_for(lambda: len(driver.commands) == 1)
        assert list(driver.commands[0].raw) == [22] * 20
    finally:
        runtime.executor.shutdown(timeout_sec=5)
        runtime.thread.join(timeout=5)
        driver.trigger_deactivate()
        driver.trigger_cleanup()
        driver.destroy_node()
        runtime.node.close()
        context.try_shutdown()


@pytest.mark.parametrize(
    "stage,ack_support,reason",
    [
        (2, 0, "不支持 ACK"),
        (3, 0, "不支持 ACK"),
        (4, 1, "执行失败"),
        (5, 1, "已被取代"),
        (2, 1, "超时"),
    ],
)
def test_force_target_needs_matching_terminal_ack(
    monkeypatch, stage, ack_support, reason
):
    from linkerbot_hand_msgs.srv import ForceSetAngles

    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge._ACK_TIMEOUT_S", 0.01)
    bridge = object.__new__(RosBridge)
    bridge.store = StateStore()
    binding = Binding("driver", SimpleNamespace(client_id=123))
    device = bridge.store.add("/hand", binding.client)
    device.interfaces = {"services": ["force_set_angles"]}
    requests = []

    def submit(binding, client, request):
        requests.append(request)
        ack = {
            "client_id": "0",
            "user_sequence": str(request.user_sequence),
            "command_id": "99",
            "stage": 3,
        }
        bridge._operation_statuses(
            device.name,
            binding,
            [
                {**ack, "user_sequence": "123"},
                {**ack, "command_id": "100"},
                {**ack, "client_id": "456"},
                {**ack, "stage": stage, "ack_support": ack_support},
            ],
        )
        return ForceSetAngles.Response(accepted=True, command_id=99)

    bridge._call_parameters = submit
    with pytest.raises(RuntimeError, match=reason):
        bridge._force_set_angles(device.name, binding, [10] * 20)
    assert len(requests) == 1 and not binding.operation_ids
    expected = [1, 0] if stage == 3 else [1, stage]
    if stage == 2 and ack_support == 1:
        expected.append(0)
    assert [s["stage"] for s in device.statuses] == expected


def test_missing_status_expires_and_never_blocks_disable(monkeypatch):
    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge._MAX_PENDING", 1)
    bridge = object.__new__(RosBridge)
    bridge.store = StateStore()
    binding = Binding("driver", SimpleNamespace(client_id=123))
    device = bridge.store.add("/hand", binding.client)
    sent = []

    def submit(*_):
        sent.append(1)
        return SimpleNamespace(accepted=True, command_id=len(sent))

    bridge._call_parameters = submit
    bridge._operate_device(device.name, binding, "enable")
    with pytest.raises(RuntimeError, match="尚未完成"):
        bridge._operate_device(device.name, binding, "enable")
    bridge._operate_device(device.name, binding, "disable")
    assert list(binding.operation_ids) == ["2"]
    binding.operation_ids["2"].deadline = 0
    bridge._expire_operations(device.name, binding)
    bridge._operation_statuses(
        device.name,
        binding,
        [{"command_id": "2", "client_id": "0", "user_sequence": "0", "stage": 3}],
    )
    assert not binding.operation_ids
    assert [(s["command_id"], s["stage"]) for s in device.statuses] == [
        ("1", 1),
        ("1", 0),
        ("2", 1),
        ("2", 0),
    ]
    assert len(sent) == 2


def test_connection_change_aborts_force_wait_before_late_ack():
    from concurrent.futures import ThreadPoolExecutor

    from linkerbot_hand_msgs.srv import ForceSetAngles

    bridge = object.__new__(RosBridge)
    bridge.store = StateStore()
    binding = Binding("driver", SimpleNamespace(client_id=123))
    device = bridge.store.add("/hand", binding.client)
    device.interfaces = {"services": ["force_set_angles"]}
    bridge._call_parameters = lambda *_: ForceSetAngles.Response(
        accepted=True, command_id=99
    )
    with ThreadPoolExecutor(max_workers=1) as executor:
        result = executor.submit(
            bridge._force_set_angles, device.name, binding, [10] * 20
        )
        deadline = time.monotonic() + 1
        while not binding.operation_ids and time.monotonic() < deadline:
            time.sleep(0.005)
        assert binding.operation_ids
        binding.reset_operations()
        with pytest.raises(RuntimeError, match="连接已变化"):
            result.result(timeout=1)
    assert not binding.operation_ids


def test_fault_diagnostics_are_separate_and_do_not_overwrite_transport_metrics():
    store = StateStore()
    device = store.add("/right/hand", SimpleNamespace())
    bridge = SimpleNamespace(store=store, bindings={"/right/hand": object()})
    RosBridge._diagnostics(
        bridge,
        DiagnosticArray(
            status=[
                DiagnosticStatus(
                    name="/right/hand: hand_driver",
                    message="operational",
                    values=[KeyValue(key="transport_bus_errors", value="0")],
                ),
                DiagnosticStatus(
                    name="/right/hand: faults",
                    level=DiagnosticStatus.ERROR,
                    message="设备报告故障",
                    values=[KeyValue(key="thumb", value="over_current: 过流")],
                ),
                DiagnosticStatus(name="/other/hand: faults", message="unrelated"),
            ]
        ),
    )
    assert device.diagnostics["values"]["transport_bus_errors"] == "0"
    assert device.faults["values"]["thumb"] == "over_current: 过流"
    store.invalidate(device)
    assert not device.faults


def test_web_description_contains_layout_without_internal_api_tables():
    from linkerbot_hand_gui.ros_bridge import _web_description

    from linkerbot_hand_msgs.msg import JointControl, RawCommandSpec, StreamPolicy

    message = HandDeviceDescription(
        model="O6",
        verified=True,
        joints=[JointControl(name="thumb")],
        commands=[RawCommandSpec(semantic="speeds")],
        streams=[
            StreamPolicy(semantic="angles", channel_names=["thumb"], stale_after_s=0.5)
        ],
        sensors=[
            TactileSensorLayout(
                sensor_name="thumb",
                fields=[
                    TactileFieldLayout(
                        semantic="fn",
                        encoding="U8",
                        element_count=4,
                        component_count=1,
                        rows=1,
                        columns=4,
                    ),
                ],
            )
        ],
    )
    value = _web_description(message)
    assert "commands" not in value and "blocked_queries" not in value
    assert value["streams"] == [{"semantic": "angles", "stale_after_s": 0.5}]
    assert len(value["sensors"][0]["fields"]) == 1
    assert value["sensors"][0]["fields"][0]["element_count"] == 4
    assert len(message.sensors[0].fields) == 1  # Already normalized by the driver.


@pytest.mark.parametrize("source_time", [0, 99, 100])
@pytest.mark.parametrize("ros_stamp", [0, 100])
def test_queued_old_state_cannot_become_ready_under_a_new_connection(
    source_time, ros_stamp
):
    from builtin_interfaces.msg import Time
    from linkerbot_hand_gui.ros_bridge import _web_description

    caps = get_declared_capabilities("O6", side="right")
    caps = replace(caps, identity=replace(caps.identity, verified=True))
    store = StateStore()
    client = SimpleNamespace(is_ready=lambda: True)
    device = store.add("/hand", client)
    old_description = _web_description(
        device_description_to_message(caps, connection_generation=1)
    )
    store.description("/hand", old_description)
    binding = Binding("same-driver", client)
    binding.state_generation, binding.state_source_floor = 2, 100
    binding.sources = {"angles": b"driver".hex()}
    new_description = _web_description(
        device_description_to_message(caps, connection_generation=2)
    )
    store.description("/hand", new_description)
    bridge = SimpleNamespace(
        bindings={"/hand": binding},
        store=store,
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=ros_stamp * 10**9)
        ),
    )
    receive = RosBridge._receiver(bridge, "/hand", binding, "angles")
    message = HandJointState(header=Header(stamp=Time(sec=ros_stamp)), raw=[17.0] * 6)
    receive(message, {"source_timestamp": source_time})
    receive(message, {"source_timestamp": 101, "publisher_gid": b"other"})
    assert "angles" not in device.samples
    assert not store.snapshot("observer")[0]["ready"]
    # A fresh publication with the identical ROS acquisition stamp is accepted,
    # including paused simulation time zero. No public generation field is needed.
    receive(message, {"source_timestamp": 101})
    assert device.samples["angles"].payload["meta"]["connection_generation"] == "2"
    assert store.snapshot("observer")[0]["ready"]


def pending_service():
    from concurrent.futures import Future

    class Client:
        def __init__(self):
            self.calls, self.removed = [], []

        def service_is_ready(self):
            return True

        def call_async(self, request):
            future = Future()
            self.calls.append(future)
            return future

        def remove_pending_request(self, future):
            self.removed.append(future)

    return Client()


def identity_rig():
    store = StateStore()
    device = store.add("/hand", None)
    device.description = {"connection_generation": "1"}
    device.interfaces = {"services": ["get_device_info"]}
    binding = Binding("driver", None)
    binding.identity_client = pending_service()
    bridge = SimpleNamespace(store=store, bindings={"/hand": binding})
    return bridge, binding, device


def initial_angles_rig():
    from unittest.mock import Mock

    store = StateStore()
    client = SimpleNamespace(
        is_ready=lambda: True,
        set_angles=Mock(return_value=SimpleNamespace(client_id=5, user_sequence=1)),
    )
    device = store.add("/hand", client)
    bounds = {"minimum": 0, "maximum": 255, "integer_only": True}
    store.description(
        device.name,
        {
            "verified": True,
            "connection_generation": "1",
            "joints": [{"raw_angle_range": bounds} for _ in range(2)],
        },
    )
    device.connection["angles_hz"] = 0.0
    device.interfaces = {"services": ["get_angles"]}
    binding = Binding("driver", client)
    binding.state_generation = 1
    service = binding.operation_clients["get_angles"] = pending_service()
    bridge = SimpleNamespace(store=store, bindings={device.name: binding})
    return bridge, binding, device, service


def angle_reply(values=(20.0, 40.0), success=True):
    from linkerbot_hand_msgs.srv import GetRawValues

    return GetRawValues.Response(success=success, raw=list(values))


def test_initial_angles_are_read_once_and_do_not_fake_a_topic_sample():
    bridge, binding, device, service = initial_angles_rig()
    device.description["verified"] = False
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    assert not service.calls
    device.description["verified"] = True
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    service.calls[0].set_result(angle_reply())
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    assert len(service.calls) == 1
    view = bridge.store.snapshot("observer")[0]
    assert view["initial_angles"] == [20, 40]
    assert "angles" not in view["streams"] and not view["history"]
    assert not view["ready"] and view["manual_ready"]
    device.client.set_angles.assert_not_called()
    bridge.store.operate(
        bridge.store.open_session(),
        {
            "device": device.name,
            "request_id": 1,
            "action": "angle",
            "epoch": view["epoch"],
            "generation": view["generation"],
            "index": 0,
            "value": 85,
        },
    )
    device.client.set_angles.assert_called_once_with([85, 40])


@pytest.mark.parametrize("failure", ["error", "rejected", "range", "short"])
def test_failed_initial_angles_never_seed_a_partial_target_or_retry(failure):
    bridge, binding, device, service = initial_angles_rig()
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    first = service.calls[0]
    if failure == "error":
        first.set_exception(RuntimeError("unavailable"))
    elif failure == "rejected":
        first.set_result(angle_reply(success=False))
    elif failure == "range":
        first.set_result(angle_reply((20.0, 256.0)))
    else:
        first.set_result(angle_reply((20.0,)))
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    assert len(service.calls) == 1
    view = bridge.store.snapshot("observer")[0]
    assert view["initial_angles"] is None and "angles" not in view["streams"]


def test_initial_angle_request_is_bound_to_its_connection():
    bridge, binding, device, service = initial_angles_rig()
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    first = service.calls[0]
    first.set_running_or_notify_cancel()
    bridge.store.description(
        device.name, dict(device.description, connection_generation="2")
    )
    device.interfaces = {"services": ["get_angles"]}
    binding.state_generation = 2
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    first.set_result(angle_reply())
    assert bridge.store.snapshot("observer")[0]["initial_angles"] is None
    assert len(service.calls) == 2
    service.calls[1].set_result(angle_reply((15.0, 25.0)))
    assert bridge.store.snapshot("observer")[0]["initial_angles"] == [15, 25]


@pytest.mark.parametrize("already_received", [True, False])
def test_live_angles_take_precedence_over_startup_service(already_received):
    bridge, binding, device, service = initial_angles_rig()
    if not already_received:
        RosBridge._refresh_initial_angles(bridge, device.name, binding)
        service.calls[0].set_running_or_notify_cancel()
    bridge.store.update(
        device.name,
        "angles",
        {"raw": [11, 22], "meta": {"sequence": "1", "connection_generation": "1"}},
    )
    if not already_received:
        service.calls[0].set_result(angle_reply())
    RosBridge._refresh_initial_angles(bridge, device.name, binding)
    assert len(service.calls) == (0 if already_received else 1)
    view = bridge.store.snapshot("observer")[0]
    assert view["streams"]["angles"]["data"]["raw"] == [11, 22]
    assert view["initial_angles"] is None


def identity_reply(serial="current"):
    from linkerbot_hand_msgs.msg import HandDeviceInfo
    from linkerbot_hand_msgs.srv import GetDeviceInfo

    return GetDeviceInfo.Response(
        success=True, info=HandDeviceInfo(serial_number=serial)
    )


def test_identity_query_stops_when_service_becomes_ambiguous():
    bridge, binding, device = identity_rig()
    RosBridge._refresh_identity(bridge, "/hand", binding)
    pending = binding.identity_future
    pending.set_running_or_notify_cancel()
    device.interfaces = {"services": []}
    RosBridge._refresh_identity(bridge, "/hand", binding)
    pending.set_result(identity_reply("other"))
    assert binding.identity_client.calls == [pending]
    assert binding.identity_client.removed == [pending]
    assert binding.identity_generation is None and not device.samples


def test_identity_request_deadline_releases_pending_request_and_retries(monkeypatch):
    now = [10.0]
    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge.time.monotonic", lambda: now[0])
    bridge, binding, device = identity_rig()
    RosBridge._refresh_identity(bridge, "/hand", binding)
    first = binding.identity_future
    assert binding.identity_generation is None
    now[0] = 10.99
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert binding.identity_future is first
    now[0] = 11.0
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert first.cancelled() and binding.identity_client.removed == [first]
    second = binding.identity_future
    assert second is not first
    second.set_result(identity_reply())
    assert binding.identity_generation == "1" and binding.identity_future is None
    assert device.samples["device_info"].payload["serial_number"] == "current"
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert len(binding.identity_client.calls) == 2


def test_old_identity_reply_cannot_complete_or_overwrite_a_new_generation():
    bridge, binding, device = identity_rig()
    RosBridge._refresh_identity(bridge, "/hand", binding)
    first = binding.identity_future
    first.set_running_or_notify_cancel()  # Simulate an RPC already being executed.
    device.description = {"connection_generation": "2"}
    RosBridge._refresh_identity(bridge, "/hand", binding)
    second = binding.identity_future
    assert binding.identity_client.removed == [first]
    first.set_result(identity_reply("stale"))
    assert "device_info" not in device.samples
    assert binding.identity_future is second and binding.identity_generation is None
    second.set_result(identity_reply("replacement"))
    assert binding.identity_generation == "2"
    assert device.samples["device_info"].payload["serial_number"] == "replacement"


@pytest.mark.parametrize("failure", ["cancel", "exception", "response"])
def test_failed_identity_request_remains_retryable(monkeypatch, failure):
    now = [10.0]
    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge.time.monotonic", lambda: now[0])
    bridge, binding, device = identity_rig()
    RosBridge._refresh_identity(bridge, "/hand", binding)
    future = binding.identity_future
    if failure == "cancel":
        future.cancel()
    elif failure == "exception":
        future.set_exception(RuntimeError("service disconnected"))
    else:
        response = identity_reply()
        response.success = False
        future.set_result(response)
    assert binding.identity_generation is None and binding.identity_future is None
    assert "device_info" not in device.samples
    now[0] += 0.5
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert len(binding.identity_client.calls) == 1
    now[0] += 0.5
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert len(binding.identity_client.calls) == 2


@pytest.mark.parametrize("failure", ["service_is_ready", "call_async"])
def test_refresh_failure_is_confined_to_its_binding(monkeypatch, failure):
    now = [10.0]
    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge.time.monotonic", lambda: now[0])
    bridge, binding, device = identity_rig()
    binding.parameter_list = pending_service()
    failed = []

    def fail(*_):
        failed.append(now[0])
        raise RuntimeError("driver went away")

    setattr(binding.identity_client, failure, fail)
    setattr(binding.parameter_list, failure, fail)
    other = bridge.store.add("/other", None)
    other.description = {"connection_generation": "1"}
    other.interfaces = device.interfaces
    second = bridge.bindings["/other"] = Binding("other", None)
    second.identity_client = pending_service()
    second.parameter_list = pending_service()
    for root, current in bridge.bindings.items():
        RosBridge._read_parameters(bridge, root, current)
        RosBridge._refresh_identity(bridge, root, current)
    assert binding.pending is binding.identity_future is None
    second.identity_future.set_result(identity_reply("online"))
    second.pending.set_result(
        SimpleNamespace(result=SimpleNamespace(names=["angles_hz"]))
    )
    assert other.samples["device_info"].payload["serial_number"] == "online"
    assert second.declared_parameters == {"angles_hz"}
    for step in range(1, 96):
        now[0] = 10 + step / 2
        RosBridge._read_parameters(bridge, "/hand", binding)
        RosBridge._refresh_identity(bridge, "/hand", binding)
    # Fast failures do not spin at refresh_graph's 0.5 s cadence.
    assert failed == [10, 10, 11, 12, 13, 16, 17, 24, 25, 40, 41, 56, 57]
    device.description["connection_generation"] = "2"
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert failed[-1] == 57.5


def test_failed_parameter_reads_back_off_and_recover_normal_interval(monkeypatch):
    now = [10.0]
    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge.time.monotonic", lambda: now[0])
    bridge, binding, _ = identity_rig()
    binding.declared_parameters = frozenset()
    client = binding.parameters = pending_service()
    for step in range(17):
        now[0] = 10 + step / 2
        RosBridge._read_parameters(bridge, "/hand", binding)
        if binding.pending is not None:
            if step < 12:
                binding.pending.set_exception(RuntimeError("failed"))
            else:
                binding.pending.set_result(SimpleNamespace(values=[]))
    # t=0, 2, 6, 8 seconds; success restores the normal 2 s interval.
    assert len(client.calls) == 4 and binding.pending is None


def test_identity_cleanup_detaches_future_before_cancelling_and_ignores_late_reply():
    from linkerbot_hand_gui.ros_bridge import _cancel_identity_request

    bridge, binding, device = identity_rig()
    RosBridge._refresh_identity(bridge, "/hand", binding)
    future = binding.identity_future
    future.set_running_or_notify_cancel()
    _cancel_identity_request(binding)
    assert binding.identity_future is None and binding.identity_deadline == 0.0
    assert binding.identity_client.removed == [future]
    bridge.bindings.clear()
    future.set_result(identity_reply("late"))
    assert not device.samples and binding.identity_generation is None


def test_identity_reply_past_client_deadline_is_not_cached(monkeypatch):
    now = [10.0]
    monkeypatch.setattr("linkerbot_hand_gui.ros_bridge.time.monotonic", lambda: now[0])
    bridge, binding, device = identity_rig()
    RosBridge._refresh_identity(bridge, "/hand", binding)
    first = binding.identity_future
    now[0] = 11.1
    first.set_result(identity_reply("late"))
    assert binding.identity_future is None and binding.identity_generation is None
    assert binding.identity_client.removed == [first] and not device.samples
    RosBridge._refresh_identity(bridge, "/hand", binding)
    assert len(binding.identity_client.calls) == 2
