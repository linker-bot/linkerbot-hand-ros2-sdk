"""Display correctness and privacy under shared multi-browser publication."""

import json

import pytest
from linkerbot_hand_gui.assets import ModelCatalog, package_share
from linkerbot_hand_gui.publication import Publication, Viewer
from linkerbot_hand_gui.store import HISTORY_SIZE, StateStore
from test_store import Client, angles, description, request


@pytest.fixture
def rig():
    store = StateStore(clock=lambda: 0)
    for name in ("left", "right"):
        store.add(name, Client())
        store.description(name, description())
        store.update(name, "angles", angles())
    publication = Publication(store, ModelCatalog(package_share() / "models"), 20)
    owner, other = store.open_session(), store.open_session()
    publication.viewers[owner] = Viewer("left")
    publication.viewers[other] = Viewer("left")
    return store, publication, owner, other


def receive(publication, frame, session):
    return json.loads(frame.message(session, publication.viewers[session]))["devices"]


def test_shared_frame_private_targets_and_live_command_checks(rig):
    store, publication, owner, other = rig
    device = store.devices["left"]
    store.operate(owner, request(device))
    frame = publication.capture()
    own = receive(publication, frame, owner)[0]
    foreign = receive(publication, frame, other)[0]
    assert own["target"][0] == 100 and not own["busy"]
    assert foreign["target"] is None and foreign["busy"]
    assert '"target"' not in frame.devices["left"].detail
    assert owner not in frame.devices["left"].detail
    # A captured ready frame never permits an edit after real readiness changes.
    device.client.ready = False
    with pytest.raises(ValueError, match="有效"):
        store.operate(owner, request(device, 2))
    assert len(device.client.calls) == 1
    fresh = receive(publication, publication.capture(), other)[0]
    assert not fresh["ready"] and not fresh["busy"] and fresh["target"] is None


def test_metadata_changes_and_selected_details_are_independent_per_browser(rig):
    store, publication, owner, other = rig
    publication.viewers[other].selected = "right"
    frame = publication.capture()
    a, b = receive(publication, frame, owner), receive(publication, frame, other)
    assert a[0]["streams"] and not a[1]["streams"]
    assert b[1]["streams"] and not b[0]["streams"]
    assert all("description" in value for value in a + b)
    second = publication.capture()
    assert second.devices["left"].metadata is frame.devices["left"].metadata
    assert all(
        "description" not in value for value in receive(publication, second, owner)
    )
    # Same revision string, new content must still reach all viewers.
    changed = description()
    changed["side"] = "right"
    store.description("left", changed)
    third = publication.capture()
    for session in (owner, other):
        value = receive(publication, third, session)[0]
        assert value["description"]["side"] == "right"
        assert value["epoch"] != a[0]["epoch"]
    store.devices["right"].connection["error"] = "offline"
    assert (
        receive(publication, publication.capture(), owner)[1]["connection"]["error"]
        == "offline"
    )


def test_history_delta_is_bounded_and_recovers_after_slow_consumer_and_switch(rig):
    store, publication, owner, _other = rig
    first = receive(publication, publication.capture(), owner)[0]
    assert first["history_reset"] and len(first["history"]) == 1
    store.update("left", "angles", angles(2))
    second = receive(publication, publication.capture(), owner)[0]
    assert not second["history_reset"]
    assert [s["meta"]["sequence"] for s in second["history"]] == ["2"]
    third = receive(publication, publication.capture(), owner)[0]
    assert not third["history_reset"] and third["history"] == []
    for sequence in range(3, HISTORY_SIZE + 5):
        store.update("left", "angles", angles(sequence))
    fallen_behind = receive(publication, publication.capture(), owner)[0]
    assert (
        fallen_behind["history_reset"] and len(fallen_behind["history"]) == HISTORY_SIZE
    )
    publication.viewers[owner].selected = "right"
    switched = receive(publication, publication.capture(), owner)
    assert switched[0]["history"] == [] and switched[1]["history_reset"]
    publication.viewers[owner].selected = "left"
    assert receive(publication, publication.capture(), owner)[0]["history_reset"]
    changed = description()
    changed["connection_generation"] = "2"
    store.description("left", changed)
    store.update("left", "angles", angles(1, generation=2))
    reconnected = receive(publication, publication.capture(), owner)[0]
    assert reconnected["history_reset"] and len(reconnected["history"]) == 1


def test_detached_captures_survive_updates_and_inputs_are_owned(rig):
    store, publication, owner, _other = rig
    value = description()
    store.description("left", value)
    value["side"] = "unexpected"
    before = publication.capture()
    previous_message = before.message(owner, Viewer("left"))
    store.update("left", "angles", angles(2))
    store.update("left", "angles", angles(2))  # republished payload replacement
    store.devices["left"].connection["error"] = "later"
    assert before.message(owner, Viewer("left")) == previous_message
    detached = store.snapshot(owner)
    detached[0]["description"]["model"] = "mutated"
    detached[0]["streams"]["angles"]["data"]["raw"][0] = -1
    assert store.devices["left"].description["model"] == "L6"
    assert store.devices["left"].samples["angles"].payload["raw"][0] == 10


def test_removal_readdition_and_new_viewers_get_complete_metadata(rig):
    store, publication, owner, _other = rig
    original = receive(publication, publication.capture(), owner)[0]
    store.remove("left")
    remaining = receive(publication, publication.capture(), owner)
    assert [d["id"] for d in remaining] == ["right"]
    assert "left" not in publication.viewers[owner].metadata
    store.add("left", Client())
    store.description("left", description())
    store.update("left", "angles", angles())
    returned = receive(publication, publication.capture(), owner)[1]
    assert returned["description"] and returned["epoch"] != original["epoch"]
    assert returned["history_reset"]
    newcomer = store.open_session()
    publication.viewers[newcomer] = Viewer("right")
    new = receive(publication, publication.capture(), newcomer)
    assert all("description" in d for d in new)
    assert new[0]["history_reset"]


def test_unwatched_devices_do_not_project_streams_or_history(rig):
    store, publication, owner, other = rig
    publication.viewers[owner].selected = "absent"
    publication.viewers[other].selected = "absent"
    frame = publication.capture()
    assert all(d.detail is None and d.history == [] for d in frame.devices.values())
    assert all(
        not d["streams"] and not d["history"]
        for d in receive(publication, frame, owner)
    )
    assert not any(d.client.calls for d in store.devices.values())


def test_selection_before_detail_capture_resets_history_when_returning(rig):
    _store, publication, owner, _other = rig
    receive(publication, publication.capture(), owner)
    # A watch message can change after the producer captured the current frame.
    for viewer in publication.viewers.values():
        viewer.selected = "right"
    next_frame = publication.capture()
    publication.viewers[owner].selected = "left"
    overview = receive(publication, next_frame, owner)[0]
    assert not overview["detail"] and overview["history"] == []
    returned = receive(publication, publication.capture(), owner)[0]
    assert returned["history_reset"] and len(returned["history"]) == 1


def test_stale_feedback_blocks_live_edits_without_resetting_displayed_target(rig):
    store, publication, owner, _other = rig
    store.operate(owner, request(store.devices["left"]))
    initial = receive(publication, publication.capture(), owner)[0]
    assert initial["ready"] and initial["target"]
    store.clock = lambda: 0.6  # angles policy is 0.5 seconds
    later = receive(publication, publication.capture(), owner)[0]
    assert "description" not in later
    assert later["streams"]["angles"]["stale"]
    assert later["streams"]["angles"]["age_s"] == pytest.approx(0.6)
    assert not later["ready"] and not later["manual_ready"]
    assert later["target"] == initial["target"]


def test_target_privacy_and_control_handoff_when_polling_is_off(rig):
    store, publication, owner, other = rig
    device = store.devices["left"]
    device.connection["angles_hz"] = 0
    store.operate(owner, request(device, value=124))
    assert receive(publication, publication.capture(), other)[0]["busy"]
    store.clock = lambda: 3.1
    frame = publication.capture()
    own = receive(publication, frame, owner)[0]
    foreign = receive(publication, frame, other)[0]
    assert not own["ready"] and own["manual_ready"]
    assert own["target"] == [124, 20, 30, 40, 50, 60]
    assert foreign["target"] is None and not foreign["busy"]
    device.interfaces["services"] = ["get_angles"]
    device.client.request_service = lambda name: {
        "success": name == "get_angles",
        "raw": [122, 20, 30, 40, 50, 60],
    }
    store.operate(other, request(device, index=1, value=125))
    assert device.client.calls[-1] == [122, 125, 30, 40, 50, 60]
    after = receive(publication, publication.capture(), owner)[0]
    assert after["busy"] and after["target"] is None


async def test_one_producer_serves_waiters_and_idles_after_last_viewer(rig):
    import asyncio
    import contextlib

    _store, publication, owner, other = rig
    publication.viewers.clear()
    producer = asyncio.create_task(publication.run())
    try:
        await asyncio.sleep(0.01)
        assert publication.version == 0
        publication.viewers[owner] = Viewer("left")
        publication.viewers[other] = Viewer("right")
        publication.wake.set()
        frames = await asyncio.wait_for(
            asyncio.gather(*[publication.next(0) for _ in range(16)]), timeout=1
        )
        assert all(frame is frames[0] for frame in frames)
        publication.viewers.clear()
        await asyncio.sleep(0.1)
        version = publication.version
        await asyncio.sleep(0.1)
        assert publication.version == version
    finally:
        producer.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await producer


def test_slow_readiness_does_not_hold_registry_lock(rig):
    import threading

    store, publication, _owner, _other = rig
    entered, release, updated = threading.Event(), threading.Event(), threading.Event()

    def slow():
        entered.set()
        assert release.wait(2)
        return True

    store.devices["left"].client.is_ready = slow
    capture = threading.Thread(target=publication.capture)
    updater = threading.Thread(
        target=lambda: (store.update("right", "angles", angles(2)), updated.set())
    )
    capture.start()
    try:
        assert entered.wait(1)
        updater.start()
        assert updated.wait(1), "one backend readiness check blocked another device"
    finally:
        release.set()
        capture.join(2)
        if updater.ident is not None:
            updater.join(2)
    assert not capture.is_alive()


def test_readiness_observed_before_reconnect_cannot_mark_new_epoch_ready(rig):
    store, publication, owner, _other = rig

    def reconnect():
        with store.lock:
            store.invalidate(store.devices["left"])
            changed = description()
            changed["connection_generation"] = "2"
            store.description("left", changed)
            store.update("left", "angles", angles(1, generation=2))
        return True

    store.devices["left"].client.is_ready = reconnect
    value = receive(publication, publication.capture(), owner)[0]
    assert not value["ready"]
    assert value["generation"] == "2"


def test_unchanged_stream_json_is_reused_but_age_and_staleness_advance(rig):
    store, publication, owner, _other = rig
    publication.capture()
    original = publication.payload_cache["left"]["angles"]
    store.clock = lambda: 0.6
    value = receive(publication, publication.capture(), owner)[0]
    assert publication.payload_cache["left"]["angles"][1] is original[1]
    assert value["streams"]["angles"]["age_s"] == pytest.approx(0.6)
    assert value["streams"]["angles"]["stale"]
    store.update("left", "angles", angles(2))
    publication.capture()
    assert publication.payload_cache["left"]["angles"][0] is not original[0]
    assert (
        json.loads(publication.payload_cache["left"]["angles"][1])["meta"]["sequence"]
        == "2"
    )


async def test_slow_capture_keeps_loop_responsive_and_drains_before_exit(rig):
    import asyncio
    import threading

    store, publication, owner, other = rig
    publication.viewers.pop(other)
    entered, release = threading.Event(), threading.Event()
    calls = []

    def blocked():
        calls.append(1)
        entered.set()
        assert release.wait(3)
        return True

    store.devices["left"].client.is_ready = blocked
    producer = asyncio.create_task(publication.run())
    try:
        assert await asyncio.to_thread(entered.wait, 1)
        # Both the timer and Viewer edits must run while capture is blocked.
        await asyncio.wait_for(asyncio.sleep(0.01), timeout=0.2)
        publication.viewers[owner].selected = "right"
        assert publication.version == 0 and len(calls) == 1
        producer.cancel()
        await asyncio.sleep(0.02)
        assert not producer.done(), "capture must drain before its backend closes"
    finally:
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await producer
    assert len(calls) == 1
    assert not any(t.name.startswith("hand-web-frames") for t in threading.enumerate())


def test_device_identity_is_published_once_outside_layout_and_value_streams(rig):
    store, publication, owner, _other = rig
    info = {
        "serial_number": "one-identity",
        "reported_side": "left",
        "meta": angles()["meta"],
    }
    store.update("left", "device_info", info)
    value = receive(publication, publication.capture(), owner)[0]
    assert value["device_info"] == info
    assert "device_info" not in value["streams"]
    assert "capabilities" not in value
    assert "serial_number" not in value["description"]
    second = receive(publication, publication.capture(), owner)[0]
    assert "device_info" not in second
