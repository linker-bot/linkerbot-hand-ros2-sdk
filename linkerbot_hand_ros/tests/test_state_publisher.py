"""Acquisition deduplication, subscription demand, ownership and clock isolation."""

import threading
from dataclasses import replace
from types import SimpleNamespace

import pytest
from linkerbot_hand import AngleFeedbackPolicy, AngleSample, DataOrigin, HandSnapshot
from linkerbot_hand.api._projections import project_snapshot
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.driver_interfaces import DriverInterfaces
from linkerbot_hand_ros.state_publisher import SnapshotPublisher
from sample_data import Node, build_force, meta, o30_force, sensor_sample, snapshot


def publish(publisher, value, **options):
    return publisher.publish_snapshot(
        value,
        ros_now_ns=99,
        angle_feedback_policy=AngleFeedbackPolicy.ADAPTIVE,
        **options,
    )


@pytest.mark.parametrize("reconnect_during_read", [False, True])
def test_state_path_drops_a_snapshot_when_its_profile_crosses_a_connection(
    reconnect_during_read,
):
    base = get_declared_capabilities("O30", side="right")
    old_caps, force = build_force(
        base,
        sensors=(sensor_sample("thumb", 1, "Fn_U8_4", bytes(4), rows=2, columns=2),),
    )
    new_caps, _ = build_force(
        base,
        sensors=(sensor_sample("thumb", 1, "xyz_I16_4", bytes(24), rows=2, columns=2),),
    )
    old = snapshot(old_caps, force=force)
    new = project_snapshot(replace(old._source, connection_generation=2), new_caps)
    current = old if reconnect_during_read else new

    def profile():
        nonlocal current
        current = new
        return new_caps

    node = Node()
    publisher = SnapshotPublisher(node, old_caps).create()
    owner = DriverInterfaces.__new__(DriverInterfaces)
    owner.snapshot = publisher
    owner._device = lambda: SimpleNamespace(
        _get_profile=profile, get_snapshot=lambda: current
    )
    owner._configuration = SimpleNamespace(
        polling_plan=SimpleNamespace(angle_feedback=AngleFeedbackPolicy.ADAPTIVE)
    )
    owner._node = SimpleNamespace(context=SimpleNamespace(ok=lambda: True))
    owner._metrics = SimpleNamespace(record_state_success=lambda: None)
    try:
        publish(publisher, old, capabilities=old_caps)
        descriptions = node.publishers["~/_internal/description"].messages
        count = len(descriptions)
        owner._publish_snapshot(old)
        assert len(descriptions) == count
        assert [f.semantic for s in descriptions[-1].sensors for f in s.fields] == [
            "fn"
        ]
        owner._publish_snapshot(new)
        assert descriptions[-1].connection_generation == 2
        assert [f.semantic for s in descriptions[-1].sensors for f in s.fields] == [
            "xyz"
        ]
    finally:
        publisher.destroy()


def test_new_device_at_generation_one_follows_previous_recovery():
    caps = get_declared_capabilities("O30", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    try:
        publisher.publish_description(caps, connection_generation=2)
        state = snapshot(caps)
        assert not publish(publisher, state, capabilities=caps)
        publisher.new_connection()
        publish(publisher, state, capabilities=caps)
        descriptions = node.publishers["~/_internal/description"].messages
        assert descriptions[-1].connection_generation == 3
        assert not publisher.publish_description_if_changed(
            caps, connection_generation=0
        )
    finally:
        publisher.destroy()


def test_failed_publish_retries_without_losing_the_acquisition():
    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    view = HandSnapshot(angles=AngleSample((1,) * 6, meta()))
    target = node.publishers["~/state/angles"]
    original = target.publish
    target.publish = lambda message: (_ for _ in ()).throw(RuntimeError("failed"))
    with pytest.raises(RuntimeError, match="failed"):
        publish(publisher, view)
    target.publish = original
    assert publish(publisher, view) == 1
    assert publish(publisher, view) == 0


@pytest.mark.parametrize("model", ["L6", "O6", "L20Lite", "L20", "L30", "O30"])
def test_destroy_releases_every_owned_publisher_once(model):
    caps = get_declared_capabilities(
        model, **({} if model == "L30" else {"side": "right"})
    )
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    assert ("~/state/faults" in node.publishers) == (model == "O30")
    assert "~/state/fault_statuses" not in node.publishers
    publisher.destroy()
    publisher.destroy()
    assert len(node.destroyed) == len(node.publishers) == len(set(node.destroyed))


def test_partial_create_rolls_back_owned_publishers():
    node = Node()
    original = node.create_lifecycle_publisher

    def create(*args, **kwargs):
        if len(node.publishers) == 4:
            raise RuntimeError("construction failed")
        return original(*args, **kwargs)

    node.create_lifecycle_publisher = create
    with pytest.raises(RuntimeError, match="construction failed"):
        SnapshotPublisher(node, get_declared_capabilities("O6", side="right")).create()
    assert len(node.destroyed) == len(node.publishers)


def test_tactile_values_follow_demand_and_keep_stamp_without_duplicate_topics():
    caps, force = o30_force()
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    for name in ("fn", "fns"):
        node.publishers[f"~/state/force_{name}"].subscribers = 0
    view = snapshot(caps, force=force)
    publish(publisher, view, capabilities=caps)
    assert not node.publishers["~/state/force_fn"].messages
    assert not {
        "~/state/tactile_sensors",
        "~/state/tactile",
        "~/state/normal_force_resultant",
        "~/state/force",
    }.intersection(node.publishers)
    for name in ("fn", "fns"):
        node.publishers[f"~/state/force_{name}"].subscribers = 1
    assert publish(publisher, view) == 2
    assert (
        node.publishers["~/state/force_fn"].messages[-1].header
        == node.publishers["~/state/force_fns"].messages[-1].header
    )
    assert publish(publisher, view) == 0


def test_query_only_excludes_command_feedback_using_health_origin():
    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    p = SnapshotPublisher(node, caps).create()
    view = HandSnapshot(angles=AngleSample((1,) * 6, meta()))
    assert (
        p.publish_snapshot(
            view,
            ros_now_ns=0,
            angle_feedback_policy=AngleFeedbackPolicy.QUERY_ONLY,
            angle_origin=DataOrigin.DEVICE_COMMAND_FEEDBACK,
        )
        == 0
    )
    assert (
        p.publish_snapshot(
            view,
            ros_now_ns=0,
            angle_feedback_policy=AngleFeedbackPolicy.QUERY_ONLY,
            angle_origin=DataOrigin.DEVICE_RESPONSE,
        )
        == 1
    )


@pytest.mark.parametrize("handover", [False, True])
def test_clock_change_before_first_publication_discards_cached_pose(handover):
    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    node._collection_clock = SimpleNamespace(revision=4)
    publisher = SnapshotPublisher(node, caps).create()
    try:
        if handover:
            publisher.publish_description(caps, connection_generation=2)
            publisher.new_connection()
        previous = HandSnapshot(angles=AngleSample((1,) * 6, meta(1)))
        node._collection_clock.revision += 1
        assert publish(publisher, previous, clock_revision=5) == 0
        assert not node.publishers["~/state/angles"].messages
        fresh = HandSnapshot(angles=AngleSample((2,) * 6, meta(2)))
        assert publish(publisher, fresh, clock_revision=5) == 1
    finally:
        publisher.destroy()


def test_clock_change_excludes_old_cache_and_preserves_physical_generation():
    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    p = SnapshotPublisher(node, caps).create()
    first = HandSnapshot(angles=AngleSample((1,) * 6, meta(1)))
    publish(p, first, capabilities=caps)
    previous = (
        node.publishers["~/_internal/description"].messages[-1].connection_generation
    )
    assert publish(p, first, capabilities=caps, clock_revision=1) == 0
    second = HandSnapshot(angles=AngleSample((2,) * 6, meta(2)))
    publish(p, second, capabilities=caps, clock_revision=1)
    message = node.publishers["~/state/angles"].messages[-1]
    assert (
        node.publishers["~/_internal/description"].messages[-1].connection_generation
        == previous
    )
    assert list(message.raw) == [2.0] * 6


def test_reconnect_reuses_sequence_without_dropping_new_samples():
    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    p = SnapshotPublisher(node, caps).create()
    from dataclasses import replace

    from linkerbot_hand.api._readings import AngleSample as NativeAngles
    from sample_data import native_meta

    view = snapshot(caps, angles=NativeAngles(raw=(1,) * 6, meta=native_meta(1)))
    publish(p, view, capabilities=caps)
    from linkerbot_hand.api._projections import project_snapshot

    view = project_snapshot(replace(view._source, connection_generation=2), caps)
    assert publish(p, view, capabilities=caps) == 1


def test_capability_update_waits_for_inflight_reusable_message():
    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    p = SnapshotPublisher(node, caps).create()
    entered = threading.Event()
    release = threading.Event()
    updated = threading.Event()
    original = node.publishers["~/state/angles"].publish

    def blocking(message):
        entered.set()
        assert release.wait(2)
        original(message)

    node.publishers["~/state/angles"].publish = blocking
    worker = threading.Thread(
        target=lambda: publish(p, HandSnapshot(angles=AngleSample((1,) * 6, meta())))
    )
    update = threading.Thread(
        target=lambda: (p.publish_description(caps), updated.set())
    )
    worker.start()
    assert entered.wait(1)
    update.start()
    try:
        assert not updated.wait(0.02)
    finally:
        release.set()
        worker.join(2)
        update.join(2)
    assert not worker.is_alive() and not update.is_alive() and updated.is_set()


def test_joint_state_without_calibration_preserves_raw_values_and_acquisition_stamp():
    caps = get_declared_capabilities("O6", side="right")
    node = Node(joint_states=True)
    publisher = SnapshotPublisher(node, caps).create()
    angles = AngleSample((0, 1, 127, 128, 254, 255), meta(7))
    view = HandSnapshot(angles=angles)
    assert publish(publisher, view) == 2
    message = node.publishers["~/joint_states"].messages[-1]
    raw_message = node.publishers["~/state/angles"].messages[-1]
    assert list(message.position) == list(angles.raw)
    assert not message.name and not message.velocity and not message.effort
    assert not message.header.frame_id
    assert message.header.stamp.sec == raw_message.header.stamp.sec == 7
    assert message.header.stamp.nanosec == raw_message.header.stamp.nanosec == 123
    assert publish(publisher, view) == 0


def test_joint_state_still_uses_raw_when_calibration_exists():
    from dataclasses import replace

    from linkerbot_hand import Confidence
    from linkerbot_hand.capabilities.types import PhysicalAngleMapping

    caps = get_declared_capabilities("O6", side="right")
    caps = replace(
        caps,
        joints=tuple(
            replace(
                j,
                physical_angle_mapping=PhysicalAngleMapping(
                    0, 255, 0.0, 1.5, Confidence.MEASURED
                ),
            )
            for j in caps.joints
        ),
    )
    node = Node(joint_states=True)
    publisher = SnapshotPublisher(node, caps).create()
    angles = AngleSample((255,) * 6, meta(7))
    publish(publisher, HandSnapshot(angles=angles))
    message = node.publishers["~/joint_states"].messages[-1]
    assert list(message.position) == [255.0] * 6
    assert not message.name and not message.velocity and not message.effort
    assert message.header.stamp.sec == 7 and message.header.stamp.nanosec == 123


def test_failed_joint_state_publish_retries_without_repeating_raw_topic():
    caps = get_declared_capabilities("O6", side="right")
    node = Node(joint_states=True)
    publisher = SnapshotPublisher(node, caps).create()
    view = HandSnapshot(angles=AngleSample((255,) * 6, meta(7)))
    target = node.publishers["~/joint_states"]
    original = target.publish
    target.publish = lambda message: (_ for _ in ()).throw(RuntimeError("failed"))
    with pytest.raises(RuntimeError, match="failed"):
        publish(publisher, view)
    target.publish = original
    assert publish(publisher, view) == 1
    assert len(node.publishers["~/state/angles"].messages) == 1
    assert len(target.messages) == 1
    assert publish(publisher, view) == 0


def test_joint_state_rejects_old_clock_samples_and_query_only_command_feedback():
    caps = get_declared_capabilities("O6", side="right")
    node = Node(joint_states=True)
    publisher = SnapshotPublisher(node, caps).create()
    view = HandSnapshot(angles=AngleSample((1,) * 6, meta(1)))
    assert publish(publisher, view) == 2
    assert publish(publisher, view, clock_revision=1) == 0
    view = HandSnapshot(angles=AngleSample((2,) * 6, meta(2)))
    assert (
        publisher.publish_snapshot(
            view,
            clock_revision=1,
            angle_feedback_policy=AngleFeedbackPolicy.QUERY_ONLY,
            angle_origin=DataOrigin.DEVICE_COMMAND_FEEDBACK,
        )
        == 0
    )
    assert publish(publisher, view, clock_revision=1) == 2
    assert len(node.publishers["~/joint_states"].messages) == 2


def test_o30_fault_topic_preserves_joint_order_and_multiple_decoded_causes():
    from linkerbot_hand.api import _readings as native
    from rclpy.serialization import deserialize_message, serialize_message
    from sample_data import native_meta

    from linkerbot_hand_msgs.msg import HandFaultState

    caps = get_declared_capabilities("O30", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    messages = node.publishers["~/state/faults"].messages
    old = replace(
        caps, identity=replace(caps.identity, verified=True, protocol_version="0.0.3")
    )
    caps = replace(
        caps, identity=replace(caps.identity, verified=True, protocol_version="0.0.4")
    )
    raw = (0,) * 11 + (3, 0x10) + (0,) * 7
    faults = native.FaultSample(
        raw, native_meta(), statuses=tuple(native.JointFaultStatus(v) for v in raw)
    )
    view = snapshot(caps, faults=faults)
    publish(publisher, snapshot(caps))
    publish(publisher, view, capabilities=old)
    assert not messages
    publish(publisher, view, capabilities=caps)
    publish(publisher, view)
    publish(publisher, view, clock_revision=1)
    assert len(messages) == 1
    msg = deserialize_message(serialize_message(messages[0]), HandFaultState)
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (1, 123)
    assert tuple(joint.joint_name for joint in msg.joints) == caps.joint_names
    assert not msg.joints[0].codes and not msg.joints[0].descriptions
    index = msg.joints[11]
    assert index.joint_name == "index_root2"
    assert dict(zip(index.codes, index.descriptions, strict=True)) == {
        "hand_layer_stall": "手层受力停止",
        "actuator_layer_stall": "执行器层受力停止",
    }
    assert list(msg.joints[12].codes) == ["unknown_fault"]
    assert not hasattr(index, "raw")
    clear = native.FaultSample(
        (0,) * 20, native_meta(2), statuses=(native.JointFaultStatus(0),) * 20
    )
    publish(publisher, snapshot(caps, faults=clear), clock_revision=1)
    assert len(messages) == 2
    assert len(messages[1].joints) == 20 and not any(
        j.codes for j in messages[1].joints
    )
    publisher.destroy()


def test_clock_change_marks_cached_fault_diagnostics_stale_until_new_acquisition():
    from dataclasses import replace

    from linkerbot_hand.api import _readings as native
    from sample_data import native_meta

    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    faults = native.FaultSample(
        (0,) * 6, native_meta(), statuses=(native.O6FaultStatus(0),) * 6
    )
    view = snapshot(caps, faults=faults)
    publish(publisher, view)
    assert publisher.faults_are_current(view, 0)
    assert not publisher.faults_are_current(view, 1)
    publish(publisher, view, clock_revision=1)
    assert not publisher.faults_are_current(view, 1)
    next_view = snapshot(caps, faults=replace(faults, meta=native_meta(2)))
    publish(publisher, next_view, clock_revision=1)
    assert publisher.faults_are_current(next_view, 1)


def test_fault_clock_isolation_does_not_depend_on_state_publication():
    from dataclasses import replace

    from linkerbot_hand.api import _readings as native
    from sample_data import native_meta

    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    faults = native.FaultSample(
        (0,) * 6, native_meta(), statuses=(native.O6FaultStatus(0),) * 6
    )
    view = snapshot(caps, faults=faults)
    assert not publisher.faults_are_current(view, 1)
    assert publisher._session == (None, 0)
    next_view = snapshot(caps, faults=replace(faults, meta=native_meta(2)))
    assert publisher.faults_are_current(next_view, 1)
    assert not publisher.faults_are_current(next_view, 2)
    empty = snapshot(caps)
    assert not publisher.faults_are_current(empty, 3)
    assert publisher.faults_are_current(next_view, 3)


def test_unchanged_tactile_fields_do_not_query_dds_subscriptions_again():
    caps, force = o30_force()
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    first = snapshot(caps, force=force)
    publish(publisher, first, capabilities=caps)

    def unexpected_query():
        pytest.fail("unchanged force fields must not query the DDS graph")

    for name in ("fn", "fns"):
        node.publishers[
            f"~/state/force_{name}"
        ].get_subscription_count = unexpected_query
    assert publish(publisher, first) == 0


def test_description_reconnect_rejects_inflight_old_snapshots_and_profiles():
    from dataclasses import replace

    from linkerbot_hand.api._projections import project_snapshot

    caps = get_declared_capabilities("O6", side="right")
    node = Node()
    publisher = SnapshotPublisher(node, caps).create()
    from linkerbot_hand.api._readings import AngleSample as NativeAngles
    from sample_data import native_meta

    old = snapshot(caps, angles=NativeAngles(raw=(1,) * 6, meta=native_meta()))
    publish(publisher, old, capabilities=caps)
    assert publisher.publish_description_if_changed(caps, connection_generation=2)
    descriptions = node.publishers["~/_internal/description"].messages
    assert descriptions[-1].connection_generation == 2
    assert publish(publisher, old, capabilities=caps) == 0
    assert not publisher.publish_description_if_changed(caps, connection_generation=1)
    publisher.publish_description(caps, connection_generation=1)
    assert descriptions[-1].connection_generation == 2
    current = project_snapshot(replace(old._source, connection_generation=2), caps)
    assert publish(publisher, current, capabilities=caps) == 1
    assert not publisher.publish_description_if_changed(caps, connection_generation=2)
    publisher.destroy()
