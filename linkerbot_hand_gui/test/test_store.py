from copy import deepcopy
from types import SimpleNamespace

import pytest
from linkerbot_hand_gui.store import HISTORY_SIZE, RequestError, StateStore


class Client:
    client_id = 2**64 - 1
    ready = True

    def __init__(self):
        self.calls = []

    def is_ready(self):
        return self.ready

    def set_angles(self, values):
        self.calls.append(list(values))
        return SimpleNamespace(client_id=self.client_id, user_sequence=len(self.calls))


def description():
    names = ["thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky"]
    raw_range = {"minimum": 0, "maximum": 255, "integer_only": True}
    return {
        "model": "L6",
        "side": "left",
        "verified": True,
        "connection_generation": "1",
        "protocol": "legacy",
        "transport": "can",
        "actions": [],
        "sensors": [],
        "angle_command_feedback": True,
        "joints": [{"name": name, "raw_angle_range": raw_range} for name in names],
        "streams": [{"semantic": "angles", "stale_after_s": 0.5}],
    }


def angles(sequence=1, generation=1, origin=1):
    return {
        "raw": [10.0, 20.0, 30.0, 40.0, 50.0, 60.0],
        "meta": {
            "sequence": str(sequence),
            "collected_at": {"sec": 100, "nanosec": sequence},
            "connection_generation": str(generation),
        },
    }


@pytest.fixture
def rig():
    now = [100.0]
    store = StateStore(clock=lambda: now[0])
    client = Client()
    device = store.add("/left/hand", client)
    store.description(device.name, description())
    store.update(device.name, "angles", angles())
    session = store.open_session()
    return store, device, client, session, now


def request(device, request_id=1, **kwargs):
    return {
        "request_id": request_id,
        "device": device.name,
        "epoch": device.epoch,
        "generation": device.generation,
        "action": "angle",
        "index": 0,
        "value": 100,
        **kwargs,
    }


def test_read_does_not_send_and_one_channel_edit_uses_feedback(rig):
    store, device, client, session, _ = rig
    for _ in range(3):
        assert store.snapshot(session)[0]["ready"]
    assert client.calls == []
    result = store.operate(session, request(device))
    assert result["values"] == [100, 20, 30, 40, 50, 60]
    assert result["client_id"] == str(2**64 - 1)
    assert client.calls == [[100, 20, 30, 40, 50, 60]]


def test_forced_edit_uses_the_whole_target_and_never_falls_back(rig):
    store, device, client, session, _ = rig
    forced = []

    def force(target):
        forced.append(target)
        if len(forced) > 1:
            raise RuntimeError("ACK timeout")
        return SimpleNamespace(client_id=client.client_id, user_sequence=100)

    client.force_set_angles = force
    with pytest.raises(RequestError, match="不可用"):
        store.operate(session, request(device, action="force_angle"))
    device.interfaces = {"services": ["force_set_angles"]}
    store.operate(session, request(device, 2, value=21))
    result = store.operate(session, request(device, 3, action="force_angle", index=1))
    assert result["user_sequence"] == "100"
    assert forced == [[21, 100, 30, 40, 50, 60]]
    with pytest.raises(RequestError, match="ACK timeout"):
        store.operate(session, request(device, 4, action="force_angle", index=2))
    assert device.owner is None and device.target is None
    assert len(forced) == 2 and len(client.calls) == 1
    device.paused = True
    with pytest.raises(RequestError, match="暂停"):
        store.operate(session, request(device, 5, action="force_angle"))
    assert len(forced) == 2


@pytest.mark.parametrize("change", ["controller", "session"])
def test_command_rechecks_device_and_session_after_topic_discovery(rig, change):
    store, device, client, session, _ = rig
    bounds = [{"minimum": 1, "maximum": 250, "integer_only": True}] * 6
    device.interfaces = {"writers": {"speeds": bounds}}

    def discover(semantic):
        assert semantic == "speeds"
        if change == "controller":
            store.description(
                device.name, dict(description(), connection_generation="2")
            )
        else:
            store.close_session(session)
        return True

    client.is_ready = discover
    client.set_speeds = client.set_angles
    with pytest.raises(RequestError, match="变化"):
        store.operate(
            session, request(device, action="command", name="speeds", values=[4] * 6)
        )
    assert client.calls == []


def test_manual_service_and_topic_use_their_own_declared_ranges(rig):
    store, device, client, session, _ = rig
    bounds = [{"minimum": 1, "maximum": 20, "integer_only": True}]
    device.interfaces = {
        "services": ["get_motion_times", "set_motion_times", "force_set_angles"],
        "writers": {"motion_times": bounds, "speeds": bounds},
    }
    device.samples.clear()
    calls = []

    def invoke(name, values):
        calls.append((name, values))
        return {"success": True, "raw": [17]}

    client.request_service = invoke
    client.is_ready = lambda semantic="angles": semantic == "speeds"
    client.set_speeds = client.set_angles
    store.snapshot(session)
    assert not calls
    result = store.operate(
        session, request(device, action="service", name="get_motion_times")
    )
    assert result["response"]["raw"] == [17]
    store.operate(
        session,
        request(device, 2, action="service", name="set_motion_times", values=[7]),
    )
    store.operate(
        session, request(device, 3, action="command", name="speeds", values=[4])
    )
    for i, (action, name, values) in enumerate(
        [
            ("service", "get_unknown", []),
            ("service", "set_motion_times", [0]),
            ("command", "speeds", [1, 2]),
            ("service", "set_motion_times", [True]),
            ("command", "speeds", [1.5]),
            ("service", "force_set_angles", [12]),
            ("service", "set_motion_times", [float("nan")]),
        ],
        4,
    ):
        with pytest.raises(RequestError):
            store.operate(
                session, request(device, i, action=action, name=name, values=values)
            )
    assert calls == [("get_motion_times", None), ("set_motion_times", [7])]
    assert client.calls == [[4]]


def test_first_sensor_layout_keeps_an_inflight_read_and_existing_feedback(rig):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    store, device, client, session, _ = rig
    initial = dict(description(), protocol="hop", tactile_state="undiscovered")
    store.description(device.name, initial)
    store.static_identity(device.name, {"serial_number": "same-device"})
    store.update(device.name, "angles", angles())
    device.interfaces = {"services": ["get_sensor_info"]}
    before = store.snapshot(session)[0]
    entered, release = Event(), Event()
    calls = []

    def read(name, values):
        calls.append((name, values))
        entered.set()
        assert release.wait(2)
        return {"success": True, "sensors": [{"sensor_name": "thumb"}]}

    client.request_service = read
    operation = request(device, action="service", name="get_sensor_info")
    with ThreadPoolExecutor(max_workers=1) as worker:
        pending = worker.submit(store.operate, session, operation)
        try:
            assert entered.wait(2)
            discovered = dict(
                initial,
                tactile_state="available",
                sensors=[{"sensor_name": "thumb", "fields": [{"semantic": "fn"}]}],
            )
            store.description(device.name, discovered)
            with pytest.raises(RequestError, match="通道忙"):
                store.operate(session, dict(operation, request_id=2))
        finally:
            release.set()
        result = pending.result(timeout=2)

    assert calls == [("get_sensor_info", None)]
    assert result["response"]["sensors"] == [{"sensor_name": "thumb"}]
    after = store.snapshot(session)[0]
    assert after["description"] == discovered
    for key in (
        "epoch",
        "generation",
        "interfaces",
        "streams",
        "history",
        "device_info",
    ):
        assert after[key] == before[key]
    # A later layout revision is not initial discovery and must invalidate edits.
    store.description(device.name, dict(discovered, sensors=[]))
    assert device.epoch != before["epoch"]


@pytest.mark.parametrize(
    "change", ["generation", "serial", "driver", "controls", "closed"]
)
def test_sensor_discovery_does_not_mask_an_unrelated_change(rig, change):
    store, device, client, session, _ = rig
    initial = dict(description(), protocol="hop", tactile_state="undiscovered")
    store.description(device.name, initial)
    store.static_identity(device.name, {"serial_number": "first"})
    device.interfaces = {"services": ["get_sensor_info"]}
    calls = []

    def read(name, values):
        calls.append(name)
        updated = dict(
            initial, tactile_state="absent", sensors=[{"sensor_type": "NO_SENSOR"}]
        )
        if change == "generation":
            updated["connection_generation"] = "2"
        elif change == "serial":
            store.static_identity(device.name, {"serial_number": "other"})
        elif change == "driver":
            store.remove(device.name)
            store.add(device.name, Client())
        elif change == "controls":
            updated["joints"] = list(reversed(updated["joints"]))
        elif change == "closed":
            store.close_session(session)
        store.description(device.name, updated)
        return {"success": True, "sensors": []}

    client.request_service = read
    with pytest.raises(RequestError, match="操作期间设备连接发生变化"):
        store.operate(
            session, request(device, action="service", name="get_sensor_info")
        )
    assert calls == ["get_sensor_info"]


def test_recover_accepts_new_verified_description_before_response(rig):
    store, device, client, session, _ = rig
    store.description(
        device.name, dict(description(), connection_generation="9", verified=False)
    )
    device.interfaces = {"services": ["recover"]}
    stale_edit = request(device, 2)

    def recover(name, values):
        assert (name, values) == ("recover", None)
        store.description(device.name, dict(description(), connection_generation="10"))
        return {"success": True}

    client.request_service = recover
    result = store.operate(session, request(device, action="service", name="recover"))
    assert result["response"]["success"] is True
    assert not store.snapshot(session)[0]["ready"]  # still waiting for new angles
    store.update(device.name, "angles", angles(generation=10))
    with pytest.raises(RequestError, match="连接已变化"):
        store.operate(session, stale_edit)
    assert not client.calls


@pytest.mark.parametrize(
    "change",
    [
        "unverified",
        "same_generation",
        "replacement",
        "closed_session",
        "offline",
        "other_service",
    ],
)
def test_new_description_does_not_validate_an_unrelated_service_reply(rig, change):
    store, device, client, session, _ = rig
    name = "get_device_info" if change == "other_service" else "recover"
    device.interfaces = {"services": [name]}
    calls = []

    def respond(operation, values):
        calls.append(operation)
        updated = dict(description(), connection_generation="2")
        if change == "unverified":
            updated["verified"] = False
        if change == "same_generation":
            updated.update(connection_generation="1", side="right")
        store.description(device.name, updated)
        if change == "replacement":
            store.remove(device.name)
            store.add(device.name, Client())
            store.description(device.name, updated)
        elif change == "closed_session":
            store.close_session(session)
        elif change == "offline":
            device.present = False
        return {"success": True}

    client.request_service = respond
    with pytest.raises(RequestError, match="操作期间设备连接发生变化"):
        store.operate(session, request(device, action="service", name=name))
    assert calls == [name]


def test_can_read_without_serial_and_verified_write_releases_target(rig):
    store, device, client, session, _ = rig
    device.description["protocol"] = "hop"
    device.interfaces = {"services": ["can_configuration"]}
    calls = []

    def configure(*args):
        calls.append(args)
        return {"mode": "can_fd", "brs": args[2], "saved": args[3]}

    client.configure_can = configure
    read = request(device, action="can_configuration", operation="read")
    assert store.operate(session, read)["can"]["mode"] == "can_fd"
    store.static_identity(device.name, {"serial_number": "0009"}, generation="1")
    store.operate(session, request(device, 2))
    write = request(
        device,
        3,
        action="can_configuration",
        operation="brs",
        serial_number="0009",
        brs=True,
        save=True,
    )
    assert store.operate(session, write)["can"]["saved"] is True
    assert calls == [("read", "", False, False, ""), ("brs", "", True, True, "0009")]
    assert device.owner is None and device.target is None


@pytest.fixture
def can_rig(rig):
    store, device, client, session, _ = rig
    device.description["protocol"] = "hop"
    device.interfaces = {"services": ["can_configuration"]}
    store.static_identity(device.name, {"serial_number": "0009"}, generation="1")
    client.configure_can = lambda *_: pytest.fail("rejected CAN request reached driver")
    return store, device, client, session


@pytest.mark.parametrize(
    "fields",
    [
        {"operation": "mode"},
        {"operation": "mode", "mode": ""},
        {"operation": "mode", "mode": "fd"},
        {"operation": "brs"},
        {"operation": "brs", "brs": 1},
        {"operation": "save", "serial_number": ""},
        {"operation": "save", "serial_number": "0031"},
        {"operation": "read", "generation": "0"},
    ],
)
def test_invalid_can_inputs_never_reach_driver(can_rig, fields):
    store, device, _, session = can_rig
    edit = request(device, action="can_configuration", serial_number="0009")
    with pytest.raises(RequestError):
        store.operate(session, {**edit, **fields})


@pytest.mark.parametrize(
    "invalid",
    [
        "no_service",
        "no_identity",
        "old_identity",
        "unverified",
        "other_owner",
        "echo",
    ],
)
def test_can_configuration_checks_current_device_and_ownership(can_rig, invalid):
    store, device, _, session = can_rig
    edit = request(
        device, action="can_configuration", operation="save", serial_number="0009"
    )
    if invalid == "no_service":
        device.interfaces.clear()
        edit["operation"] = "read"
    elif invalid == "no_identity":
        device.samples.pop("device_info")
    elif invalid == "old_identity":
        device.samples["device_info"].identity_generation = "0"
    elif invalid == "unverified":
        device.description["verified"] = False
    elif invalid == "other_owner":
        store.operate(store.open_session(), request(device))
    elif invalid == "echo":
        device.connection["angle_echo_test"] = True
    with pytest.raises(RequestError):
        store.operate(session, edit)


@pytest.mark.parametrize(
    "change", ["replacement", "closed_session", "offline", "reconnected"]
)
def test_can_configuration_rejects_stale_success(can_rig, change):
    store, device, client, session = can_rig
    calls = []

    def configure(*args):
        calls.append(args)
        if change == "replacement":
            store.remove(device.name)
            store.add(device.name, Client())
        elif change == "closed_session":
            store.close_session(session)
        elif change == "offline":
            device.present = False
        else:
            store.description(
                device.name, dict(device.description, connection_generation="2")
            )
        return {"saved": True}

    client.configure_can = configure
    edit = request(
        device, action="can_configuration", operation="save", serial_number="0009"
    )
    with pytest.raises(RequestError, match="操作期间设备连接发生变化"):
        store.operate(session, edit)
    assert len(calls) == 1


@pytest.mark.parametrize(
    "value", [float("nan"), float("inf"), -1, 256, 1.1, True, "4", None]
)
def test_invalid_values_never_publish(rig, value):
    store, device, client, session, _ = rig
    with pytest.raises(RequestError):
        store.operate(session, request(device, value=value))
    assert not client.calls


def test_pause_invalidates_buffered_edits_and_resume_never_replays(rig):
    store, device, client, session, now = rig
    buffered = request(device, 2)
    store.operate(session, request(device, 1, action="pause"))
    with pytest.raises(RequestError, match="连接已变化"):
        store.operate(session, buffered)
    store.operate(session, request(device, 3, action="resume"))
    assert not client.calls
    now[0] += 0.1
    store.operate(session, request(device, 4))
    assert len(client.calls) == 1


def test_replay_is_rejected(rig):
    store, device, client, session, now = rig
    command = request(device)
    store.operate(session, command)
    now[0] += 0.1
    with pytest.raises(RequestError, match="序号"):
        store.operate(session, command)
    assert len(client.calls) == 1


def test_sequential_edits_do_not_require_a_minimum_interval(rig):
    store, device, client, session, _ = rig
    store.operate(session, request(device, 1, value=101))
    store.operate(session, request(device, 2, index=2, value=103))
    assert client.calls == [[101, 20, 30, 40, 50, 60], [101, 20, 103, 40, 50, 60]]


def test_feedback_after_lease_expiry_cannot_overwrite_a_target(rig):
    store, device, client, session, now = rig
    store.operate(session, request(device, 1, value=101))
    now[0] += 0.1
    store.operate(session, request(device, 2, index=2, value=103))
    assert client.calls[-1] == [101, 20, 103, 40, 50, 60]
    now[0] += 3.1
    store.update(device.name, "angles", angles(2))
    assert store.snapshot(session)[0]["target"] == client.calls[-1]
    store.operate(session, request(device, 3, index=2, value=104))
    assert client.calls[-1] == [101, 20, 104, 40, 50, 60]


def test_manual_edits_without_polling_keep_the_complete_target_but_not_echo(rig):
    store, device, client, session, now = rig
    device.connection.update(angles_hz=0, angle_echo_configurable=True)
    device.interfaces = {"services": ["force_set_angles"]}
    forced = []

    def force(values):
        forced.append(list(values))
        return SimpleNamespace(client_id=client.client_id, user_sequence=2)

    client.force_set_angles = force
    client.set_angle_echo = lambda _: pytest.fail("echo requires fresh feedback")
    now[0] += 10
    view = store.snapshot(session)[0]
    assert not view["ready"] and view["manual_ready"]
    assert view["streams"]["angles"]["stale"]
    with pytest.raises(RequestError):
        store.operate(session, request(device, action="angle_echo_test", enabled=True))
    store.operate(session, request(device, 2, value=101))
    now[0] += 3.1
    store.operate(session, request(device, 3, action="force_angle", index=2, value=103))
    assert client.calls == [[101, 20, 30, 40, 50, 60]]
    assert forced == [[101, 20, 103, 40, 50, 60]]
    assert store.snapshot(session)[0]["target"] == forced[0]


@pytest.mark.parametrize("change", ["pause", "release", "takeover", "disconnect"])
def test_stopped_polling_refreshes_one_full_pose_on_control_change(rig, change):
    store, device, client, session, now = rig
    device.connection["angles_hz"] = 0
    device.interfaces["services"] = ["get_angles"]
    reads = []
    client.request_service = lambda name: (
        reads.append(name) or {"success": True, "raw": [150, 109, 80, 90, 100, 110]}
    )
    store.operate(session, request(device, value=150))
    if change == "pause":
        store.operate(session, request(device, 2, action="pause"))
        store.operate(session, request(device, 3, action="resume"))
    elif change == "release":
        store.operate(session, request(device, 2, action="release"))
    else:
        if change == "disconnect":
            store.close_session(session)
        now[0] += 4
        session = store.open_session()
    store.operate(session, request(device, 4, index=1, value=140))
    assert client.calls[-1] == [150, 140, 80, 90, 100, 110]
    store.operate(session, request(device, 5, index=2, value=75))
    assert client.calls[-1] == [150, 140, 75, 90, 100, 110]
    assert reads == ["get_angles"]
    assert device.samples["angles"].payload == angles()


@pytest.mark.parametrize(
    "failure", ["missing", "service", "partial", "reconnect", "close", "error"]
)
def test_stopped_polling_never_falls_back_to_history_on_failed_refresh(rig, failure):
    store, device, client, session, _ = rig
    device.connection["angles_hz"] = 0
    if failure != "missing":
        device.interfaces["services"] = ["get_angles"]
    store.operate(session, request(device, value=150))
    store.operate(session, request(device, 2, action="release"))

    def read(name):
        assert name == "get_angles" and failure != "missing"
        if failure == "reconnect":
            store.description(
                device.name, dict(description(), connection_generation="2")
            )
        if failure == "close":
            store.close_session(session)
        if failure == "error":
            raise RuntimeError("timeout")
        return {
            "success": failure != "service",
            "raw": [150] * (5 if failure == "partial" else 6),
        }

    client.request_service = read
    with pytest.raises(RequestError):
        store.operate(session, request(device, 3, index=1, value=140))
    assert len(client.calls) == 1


@pytest.mark.parametrize("change", ["unknown_rate", "uncertain", "inactive"])
def test_stale_angles_require_confirmed_polling_off_and_active_driver(rig, change):
    store, device, client, session, now = rig
    now[0] += 10
    if change != "unknown_rate":
        device.connection["angles_hz"] = 0
    if change == "uncertain":
        device.connection["polling_uncertain"] = True
    if change == "inactive":
        client.ready = False
    assert not store.snapshot(session)[0]["manual_ready"]
    with pytest.raises(RequestError):
        store.operate(session, request(device))
    assert not client.calls


def test_no_polling_after_reconnect_requires_a_complete_new_baseline(rig):
    store, device, client, session, _ = rig
    device.connection["angles_hz"] = 0
    store.operate(session, request(device, value=101))
    store.description(device.name, dict(description(), connection_generation="2"))
    store.update(device.name, "angles", angles(2, generation=1))
    # Neither the previous hand's target nor its feedback can fill other axes.
    with pytest.raises(RequestError, match="请先开启角度查询或选择整手预设$"):
        store.operate(session, request(device, 2, index=1))
    assert len(client.calls) == 1
    pose = request(device, 3, pose="open")
    del pose["index"], pose["value"]
    store.operate(session, pose)
    store.operate(session, request(device, 4, index=1, value=78))
    assert client.calls[1:] == [[255] * 6, [255, 78, 255, 255, 255, 255]]


def test_hand_without_presets_requires_fresh_feedback_after_reconnect(rig):
    store, device, client, session, _ = rig
    store.description(
        device.name,
        dict(description(), model="A30", protocol="hop", connection_generation="2"),
    )
    device.connection["angles_hz"] = 0
    with pytest.raises(RequestError, match="尚无完整角度，请先开启角度查询$"):
        store.operate(session, request(device))
    assert not client.calls


def test_two_browser_sessions_cannot_interleave_targets(rig):
    store, device, client, session, now = rig
    other = store.open_session()
    store.operate(session, request(device))
    now[0] += 0.1
    with pytest.raises(RequestError, match="另一浏览器"):
        store.operate(other, request(device))
    store.close_session(session)
    store.operate(other, request(device, 2, index=1, value=102))
    assert client.calls[-1] == [10, 102, 30, 40, 50, 60]


def test_missing_sample_is_not_current_feedback(rig):
    store, device, client, session, _ = rig
    device.samples.clear()
    store.update(device.name, "angles", angles(0))
    assert not store.snapshot(session)[0]["ready"]
    with pytest.raises(RequestError):
        store.operate(session, request(device))
    assert not client.calls


def test_stale_receive_does_not_reset_age_and_history_is_bounded(rig):
    store, device, _client, session, now = rig
    now[0] += 2.1
    store.update(device.name, "angles", angles())
    assert not store.snapshot(session)[0]["ready"]
    for sequence in range(2, HISTORY_SIZE + 100):
        store.update(device.name, "angles", angles(sequence))
    snapshot = store.snapshot(session)[0]
    assert len(snapshot["history"]) == HISTORY_SIZE
    assert snapshot["history_overwritten"] == 99
    snapshot["streams"]["angles"]["data"]["raw"][0] = 255
    assert device.samples["angles"].payload["raw"][0] == 10


def test_republished_sample_age_is_not_counted_twice(rig):
    store, device, _client, session, now = rig
    now[0] += 0.2
    cached = angles()
    store.update(device.name, "angles", cached)
    now[0] += 0.1
    snapshot = store.snapshot(session)[0]
    assert snapshot["ready"]
    assert snapshot["streams"]["angles"]["age_s"] == pytest.approx(0.3)
    # A reset driver age still cannot make that physical sample younger.
    store.update(device.name, "angles", angles())
    assert store.snapshot(session)[0]["streams"]["angles"]["age_s"] == pytest.approx(
        0.3
    )


def test_reconnect_and_identity_changes_reject_old_commands(rig):
    store, device, client, session, _ = rig
    old = request(device)
    changed = description()
    changed["connection_generation"] = "2"
    store.description(device.name, changed)
    store.update(device.name, "angles", angles(1, generation=2))
    with pytest.raises(RequestError, match="连接已变化"):
        store.operate(session, old)
    store.update(device.name, "angles", angles(100, generation=1))
    assert device.generation == "2"
    different = deepcopy(description())
    different["side"] = "right"
    store.description(device.name, different)
    assert not device.samples
    assert not client.calls


def test_client_failure_releases_target_and_propagates_reason(rig):
    store, device, client, session, _ = rig

    def fail(_values):
        raise RuntimeError("driver inactive")

    client.set_angles = fail
    with pytest.raises(RequestError, match="driver inactive"):
        store.operate(session, request(device))
    assert device.owner is None and device.target is None


def test_ambiguous_order_never_publishes(rig):
    store, device, _client, session, _ = rig
    device.description["joints"] = device.description["joints"][:-1]
    assert not store.snapshot(session)[0]["ready"]
    with pytest.raises(RequestError):
        store.operate(session, request(device))


def test_driver_failure_blocks_new_edits(rig):
    store, device, client, session, _ = rig
    client.ready = False
    assert not store.snapshot(session)[0]["ready"]
    with pytest.raises(RequestError):
        store.operate(session, request(device))


def test_failed_latest_command_releases_merge_baseline(rig):
    store, device, client, session, now = rig
    store.operate(session, request(device, value=100))
    store.command_status(
        device.name,
        [
            {
                "client_id": str(client.client_id),
                "user_sequence": "1",
                "stage": 4,
                "error_message": "failed",
            }
        ],
    )
    assert device.target is None and device.owner is None
    now[0] += 0.1
    store.operate(session, request(device, 2, index=1, value=102))
    assert client.calls[-1] == [10, 102, 30, 40, 50, 60]


def test_coalesced_ros_status_keeps_real_history_and_failure_reason(rig):
    store, device, client, session, _ = rig
    store.operate(session, request(device))
    status = {
        "client_id": str(client.client_id),
        "user_sequence": "1",
        "stage": 4,
        "sent_frames": 1,
        "error_code": "timeout",
        "error_message": "reply timed out",
        "transitions": [
            {"stage": 1, "sent_frames": 0},
            {"stage": 2, "sent_frames": 1},
            {"stage": 4, "sent_frames": 1},
        ],
    }
    store.command_status(device.name, [status, status])
    assert [s["stage"] for s in device.statuses] == [1, 2, 4]
    assert [s["sent_frames"] for s in device.statuses] == [0, 1, 1]
    assert all(s["error_message"] == "" for s in list(device.statuses)[:2])
    assert device.statuses[-1]["error_message"] == "reply timed out"
    assert device.owner is None and device.target is None


def test_other_client_history_cannot_change_local_status_or_edit_lease(rig):
    store, device, _client, session, _ = rig
    store.operate(session, request(device))
    store.command_status(
        device.name,
        [
            {
                "client_id": "123",
                "user_sequence": "1",
                "stage": 4,
                "transitions": [{"stage": 4, "sent_frames": 0}],
            }
        ],
    )
    assert not device.statuses
    assert device.owner == session


def test_transfer_delay_counts_toward_sample_age_and_rejects_edit(rig):
    store, device, client, session, now = rig
    observed = now[0]
    now[0] += 0.2
    caps = description()
    caps["streams"][0]["stale_after_s"] = 0.033
    store.description(device.name, caps)
    store._update_owned(device.name, "angles", angles(2), observed_at=observed)
    view = store.snapshot(session)[0]
    assert view["streams"]["angles"]["age_s"] == pytest.approx(0.2)
    assert not view["ready"]
    with pytest.raises(RequestError, match="反馈"):
        store.operate(session, request(device))
    assert not client.calls


@pytest.mark.parametrize(
    "change", ["disconnect", "invalidate", "remove", "none", "failed", "stale"]
)
def test_slow_send_does_not_hold_registry_or_restore_invalid_lease(rig, change):
    import threading
    from concurrent.futures import ThreadPoolExecutor

    store, device, client, session, now = rig
    entered, release = threading.Event(), threading.Event()
    original = client.set_angles

    def slow(values):
        entered.set()
        assert release.wait(3)
        if change == "failed":
            store.command_status(
                device.name,
                [
                    {
                        "client_id": str(client.client_id),
                        "user_sequence": "1",
                        "stage": 4,
                    }
                ],
            )
        return original(values)

    client.set_angles = slow
    other = Client()
    second = store.add("second", other)
    store.description(second.name, description())
    store.update(second.name, "angles", angles())
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(store.operate, session, request(device))
        try:
            assert entered.wait(1)
            # Same-device pause rejects, never queues behind the current send.
            with pytest.raises(RequestError, match="忙"):
                store.operate(store.open_session(), request(device, action="pause"))
            # Another device can update, publish and send while the first blocks.
            now[0] += 0.01
            store.update(second.name, "angles", angles(2))
            assert store.operate(session, request(second, 2))["action"] == "angle"
            assert len(store._capture_publication({second.name})[0]) == 2
            if change == "disconnect":
                store.close_session(session)
            elif change == "invalidate":
                with store.lock:
                    store.invalidate(device)
            elif change == "remove":
                store.remove(device.name)
            elif change == "stale":
                now[0] += 3
        finally:
            release.set()
        if change in ("disconnect", "invalidate", "remove"):
            with pytest.raises(RequestError, match="变化"):
                future.result(1)
        else:
            assert future.result(1)["action"] == "angle"
    assert len(client.calls) == 1 and len(other.calls) == 1
    assert device.paused is False
    if change != "none":
        assert device.owner is None or change == "remove"
        assert device.target is None or change == "remove"


def test_lock_wait_is_counted_even_without_explicit_transfer_anchor(rig):
    import threading
    from concurrent.futures import ThreadPoolExecutor

    store, device, _, session, now = rig
    observed = threading.Event()
    original_clock = store.clock

    def clock():
        value = original_clock()
        observed.set()
        return value

    store.clock = clock
    with ThreadPoolExecutor(max_workers=1) as pool:
        with store.lock:
            future = pool.submit(store.update, device.name, "angles", angles(2))
            assert observed.wait(1)
            now[0] += 0.2
        future.result(1)
    assert store.snapshot(session)[0]["streams"]["angles"]["age_s"] == pytest.approx(
        0.2
    )


def test_backend_readiness_error_is_a_request_rejection(rig):
    store, device, client, session, _ = rig

    def broken():
        raise RuntimeError("backend stopped")

    client.is_ready = broken
    with pytest.raises(RequestError, match="backend stopped"):
        store.operate(session, request(device))
    assert not client.calls
    assert device.control_lock.acquire(blocking=False)
    device.control_lock.release()


def test_query_switches_preserve_history_and_require_new_angle_feedback(rig):
    store, device, client, session, _ = rig
    device.connection = {
        "angles_hz": 50,
        "force_hz": 30,
        "force_resume_hz": 30,
        "polling_configurable": True,
    }
    store.update(device.name, "tactile", angles())
    calls = []

    def configure(angles_enabled, force_enabled):
        calls.append((angles_enabled, force_enabled))
        return {
            "angles_hz": 50 if angles_enabled else 0,
            "force_hz": 30 if force_enabled else 0,
        }

    client.set_polling = configure
    store.operate(
        session,
        request(device, action="polling", angles_enabled=False, force_enabled=False),
    )
    view = store.snapshot(session)[0]
    assert not view["ready"] and view["manual_ready"]
    assert view["streams"]["tactile"]["query_disabled"]
    assert view["streams"]["tactile"]["stale"]
    assert view["streams"]["angles"]["query_disabled"]
    assert view["streams"]["angles"]["data"]["raw"] == angles()["raw"]
    store.operate(
        session,
        request(
            device,
            request_id=2,
            action="polling",
            angles_enabled=True,
            force_enabled=True,
        ),
    )
    resumed = store.snapshot(session)[0]
    assert not resumed["ready"] and not resumed["manual_ready"]
    assert resumed["streams"]["angles"]["stale"]
    store.update(device.name, "angles", angles(sequence=2))
    assert store.snapshot(session)[0]["ready"]
    assert calls == [(False, False), (True, True)]
    assert client.calls == []


def test_tactile_toggle_and_angle_restart_preserve_targets_without_replay(rig):
    store, device, client, session, _ = rig
    device.connection.update(angles_hz=50, force_hz=30, polling_configurable=True)
    client.set_polling = lambda angles, force: {
        "angles_hz": 50 if angles else 0,
        "force_hz": 30 if force else 0,
    }

    def change(request_id, enabled):
        store.operate(
            session,
            request(
                device,
                request_id,
                action="polling",
                angles_enabled=enabled,
                force_enabled=False,
            ),
        )
        return store.snapshot(session)[0]

    target = store.operate(session, request(device, value=101))["values"]
    tactile_off = change(2, True)
    assert tactile_off["ready"] and not tactile_off["streams"]["angles"]["stale"]
    assert tactile_off["target"] == target
    assert change(3, False)["target"] == target
    resumed = change(4, True)
    assert resumed["target"] == target
    with pytest.raises(RequestError):
        store.operate(session, request(device, 5, index=2))
    store.update(device.name, "angles", angles(2))
    assert store.snapshot(session)[0]["manual_ready"]
    store.operate(session, request(device, 6, index=2, value=103))
    assert client.calls == [[101, 20, 30, 40, 50, 60], [101, 20, 103, 40, 50, 60]]


def test_query_switch_validates_ownership_and_types(rig):
    store, device, client, session, _ = rig
    device.connection["polling_configurable"] = True
    client.set_polling = lambda *_: pytest.fail("must not reach backend")
    with pytest.raises(RequestError, match="布尔"):
        store.operate(
            session,
            request(device, action="polling", angles_enabled=1, force_enabled=False),
        )
    device.owner = store.open_session()
    device.lease_until = 200
    with pytest.raises(RequestError, match="另一浏览器"):
        store.operate(
            session,
            request(
                device,
                request_id=2,
                action="polling",
                angles_enabled=False,
                force_enabled=False,
            ),
        )


def test_failed_query_switch_blocks_control_until_settings_are_confirmed(rig):
    store, device, client, session, _ = rig
    device.connection = {"angles_hz": 50, "force_hz": 30, "polling_configurable": True}
    device.owner, device.target = session, [100] * 6
    device.lease_until = 200
    old_epoch = device.epoch

    def timeout(*_):
        raise RuntimeError("setting timed out, may have applied")

    client.set_polling = timeout
    with pytest.raises(RequestError, match="timed out"):
        store.operate(
            session,
            request(
                device, action="polling", angles_enabled=False, force_enabled=False
            ),
        )
    assert device.epoch != old_epoch
    assert device.owner is None and device.target is None
    store.update(device.name, "angles", angles(2))
    assert not store.snapshot(session)[0]["ready"]
    assert store.snapshot(session)[0]["streams"]["angles"]["stale"]
    client.set_polling = lambda *_: {"angles_hz": 50, "force_hz": 30}
    store.operate(
        session,
        request(
            device,
            request_id=2,
            action="polling",
            angles_enabled=True,
            force_enabled=True,
        ),
    )
    assert not store.snapshot(session)[0]["ready"]
    store.update(device.name, "angles", angles(3))
    assert store.snapshot(session)[0]["ready"]
    assert not client.calls


@pytest.mark.parametrize(
    "angle_hz, force_hz", [(75, 20), (1600, 1200), (100000, 2500.5)]
)
def test_frequency_update_passes_validated_rates_without_motion(
    rig, angle_hz, force_hz
):
    store, device, client, session, _ = rig
    device.connection["polling_configurable"] = True
    received = []

    def configure(a, f, **rates):
        received.append((a, f, rates))
        return rates

    client.set_polling = configure
    store.operate(
        session,
        request(
            device,
            action="polling",
            angles_enabled=True,
            force_enabled=True,
            angles_hz=angle_hz,
            force_hz=force_hz,
        ),
    )
    assert received == [
        (True, True, {"angles_hz": float(angle_hz), "force_hz": float(force_hz)})
    ]
    assert not client.calls
    with pytest.raises(RequestError, match="频率"):
        store.operate(
            session,
            request(
                device,
                request_id=2,
                action="polling",
                angles_enabled=True,
                force_enabled=True,
                angles_hz=float("nan"),
            ),
        )


@pytest.mark.parametrize("field", ["angles_hz", "force_hz"])
@pytest.mark.parametrize(
    "value",
    [float("nan"), float("inf"), -float("inf"), -1, True, "1600", None, 10**400],
)
def test_invalid_query_frequency_is_rejected_before_backend_call(rig, field, value):
    store, device, client, session, _ = rig
    device.connection["polling_configurable"] = True
    client.set_polling = lambda *a, **kw: pytest.fail("must not reach backend")
    with pytest.raises(RequestError, match="有限非负数"):
        store.operate(
            session,
            request(
                device,
                action="polling",
                angles_enabled=True,
                force_enabled=True,
                **{field: value},
            ),
        )


def test_enable_disable_are_capability_gated_and_clear_old_targets(rig):
    store, device, client, session, _ = rig
    calls = []
    client.operate = lambda action: (
        calls.append(action)
        or SimpleNamespace(client_id=client.client_id, user_sequence=len(calls))
    )
    with pytest.raises(RequestError, match="不支持"):
        store.operate(session, request(device, action="enable"))
    assert not calls
    device.description["actions"] = ["enable", "disable"]
    device.samples.clear()  # Power operations do not require angle polling.
    device.target = [50] * 6
    device.owner = session
    device.lease_until = 200
    old_epoch = device.epoch
    result = store.operate(session, request(device, request_id=2, action="disable"))
    assert result["action"] == "disable" and calls == ["disable"]
    assert device.paused and device.owner is None and device.target is None
    assert device.epoch != old_epoch
    store.operate(session, request(device, request_id=3, action="enable"))
    assert calls == ["disable", "enable"]
    assert device.paused  # Explicit resume, never replay old motion.
    assert not client.calls


def test_failed_disable_keeps_web_motion_paused(rig):
    store, device, client, session, _ = rig
    device.description["actions"] = ["disable"]

    def fail(_):
        raise RuntimeError("device rejected operation")

    client.operate = fail
    with pytest.raises(RequestError, match="device rejected"):
        store.operate(session, request(device, action="disable"))
    assert device.paused and device.target is None


def test_old_polling_failure_preserves_reconnected_state(rig):
    store, device, client, session, _ = rig
    device.connection["polling_configurable"] = True
    epochs = []

    def reconnect(*_):
        store.invalidate(device)
        epochs.append(device.epoch)
        raise RuntimeError("old timeout")

    client.set_polling = reconnect
    with pytest.raises(RequestError, match="old timeout"):
        store.operate(
            session,
            request(device, action="polling", angles_enabled=True, force_enabled=True),
        )
    assert epochs == [device.epoch]
    assert not device.connection.get("polling_uncertain")


def test_echo_test_is_explicit_exclusive_and_does_not_submit_browser_angles(rig):
    store, device, client, session, _now = rig
    device.connection["angle_echo_configurable"] = True
    calls = []
    client.set_angle_echo = lambda enabled, lease: (
        calls.append(enabled) or {"angle_echo_test": enabled}
    )
    store.operate(session, request(device, action="angle_echo_test", enabled=True))
    assert calls == [True]
    assert device.connection["angle_echo_test"] is True
    with pytest.raises(RequestError, match="先关闭"):
        store.operate(
            session, request(device, request_id=2, action="angle", index=0, value=50)
        )
    other = store.open_session()
    with pytest.raises(RequestError, match="另一浏览器"):
        store.operate(other, request(device, action="angle_echo_test", enabled=True))
    store.operate(
        session, request(device, request_id=3, action="angle_echo_test", enabled=False)
    )
    assert calls == [True, False]
    assert not client.calls


@pytest.mark.parametrize(
    "fault",
    [
        "ros_stop",
        "released",
        "expired",
        "old_start",
        "other",
        "during_renewal",
        "legacy",
    ],
)
def test_old_heartbeats_cannot_start_or_take_over_echo(rig, fault):
    store, device, client, session, now = rig
    device.connection["angle_echo_configurable"] = True
    calls = []

    def echo(enabled, lease):
        assert lease
        calls.append((enabled, lease))
        if fault == "during_renewal" and len(calls) == 3:
            device.connection["angle_echo_test"] = False
            store._release(device)
        return {"angle_echo_test": enabled is not False}

    client.set_angle_echo = echo
    store.operate(session, request(device, action="angle_echo_test", enabled=True))
    store.operate(
        session, request(device, 2, action="angle_echo_test", enabled=True, renew=1)
    )
    assert calls == [(True, device.echo_lease), (None, device.echo_lease)]
    kwargs = {"renew": 1}
    if fault in ("ros_stop", "legacy"):
        device.connection["angle_echo_test"] = False
        store._release(device)
        if fault == "legacy":
            kwargs.clear()
    if fault == "released":
        store.operate(session, request(device, 3, action="release"))
    if fault == "expired":
        now[0] += 6
        store.update(device.name, "angles", angles(2))
    if fault == "other":
        session = store.open_session()
    if fault == "old_start":
        store.operate(
            session, request(device, 3, action="angle_echo_test", enabled=False)
        )
        store.operate(
            session, request(device, 4, action="angle_echo_test", enabled=True, renew=0)
        )
        assert calls[-1][1] != calls[0][1]
    before = len(calls)
    with pytest.raises(RequestError):
        store.operate(
            session,
            request(device, 5, action="angle_echo_test", enabled=True, **kwargs),
        )
    if fault == "during_renewal":
        assert not device.connection["angle_echo_test"] and not device.echo_lease
        assert calls[-1][0] is None
    else:
        assert len(calls) == before


def test_echo_readiness_never_holds_registry_and_rechecks_session(rig):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    store, device, client, session, _ = rig
    device.connection["angle_echo_configurable"] = True
    entered, release = Event(), Event()

    def slow_ready():
        entered.set()
        assert release.wait(3)
        return True

    client.is_ready = slow_ready
    client.set_angle_echo = lambda *_: pytest.fail("session already closed")
    with ThreadPoolExecutor(2) as executor:
        attempt = executor.submit(
            store.operate,
            session,
            request(device, action="angle_echo_test", enabled=True),
        )
        try:
            assert entered.wait(2)
            executor.submit(store.close_session, session).result(timeout=1)
        finally:
            release.set()
        with pytest.raises(RequestError):
            attempt.result(timeout=1)


def test_each_device_accepts_only_its_own_echo_start_id(rig):
    store, left, _, session, _ = rig
    right = store.add("/right/hand", Client())
    store.description(right.name, dict(description(), side="right"))
    store.update(right.name, "angles", angles())
    calls = []
    for number, device in enumerate((left, right), 1):
        device.connection["angle_echo_configurable"] = True
        device.client.set_angle_echo = lambda enabled, lease: (
            calls.append((enabled, lease)) or {"angle_echo_test": True}
        )
        store.operate(
            session,
            request(device, number, action="angle_echo_test", enabled=True, renew=0),
        )
    with pytest.raises(RequestError):
        store.operate(
            session, request(left, 3, action="angle_echo_test", enabled=True, renew=2)
        )
    store.operate(
        session, request(left, 4, action="angle_echo_test", enabled=True, renew=1)
    )
    store.operate(
        session, request(right, 5, action="angle_echo_test", enabled=True, renew=2)
    )
    assert calls == [
        (True, left.echo_lease),
        (True, right.echo_lease),
        (None, left.echo_lease),
        (None, right.echo_lease),
    ]


def test_layout_change_preserves_only_identity_for_the_matching_generation(rig):
    store, device, _client, _session, _ = rig
    info = {"serial_number": "actual-device", "meta": angles()["meta"]}
    store.update(device.name, "device_info", info)
    changed = description()
    changed["sensors"] = [{"sensor_name": "thumb", "fields": []}]
    store.description(device.name, changed)
    assert device.samples["device_info"].payload == info
    assert "angles" not in device.samples
    changed["connection_generation"] = "2"
    store.description(device.name, changed)
    assert "device_info" not in device.samples


def test_identity_arriving_before_new_description_is_not_lost(rig):
    store, device, _client, session, _ = rig
    info = {"serial_number": "new-device", "meta": angles(generation=2)["meta"]}
    store.update(device.name, "device_info", info)
    assert not store.snapshot(session)[0]["ready"]
    assert store.snapshot(session)[0]["device_info"] is None
    changed = description()
    changed["connection_generation"] = "2"
    store.description(device.name, changed)
    assert device.samples["device_info"].payload == info
    assert device.generation is None
    store.update(device.name, "angles", angles(generation=2))
    assert store.snapshot(session)[0]["ready"]


def test_clock_rollback_preserves_identity_but_invalidates_old_edits(rig):
    store, device, _client, session, _ = rig
    info = {"serial_number": "actual-device", "meta": angles()["meta"]}
    store.update(device.name, "device_info", info)
    buffered = request(device)
    sample = angles(sequence=2)
    sample["meta"]["collected_at"]["sec"] = 10
    store.update(device.name, "angles", sample)
    view = store.snapshot(session)[0]
    assert view["ready"]
    assert view["device_info"] == info
    assert len(view["history"]) == 1
    with pytest.raises(RequestError, match="连接已变化"):
        store.operate(session, buffered)
    store.update(device.name, "angles", angles(sequence=3))
    assert store.snapshot(session)[0]["device_info"] == info


def test_new_connection_sample_clears_previous_identity(rig):
    store, device, _client, session, _ = rig
    info = {"serial_number": "old-device", "meta": angles()["meta"]}
    store.update(device.name, "device_info", info)
    # A newly verified connection must not inherit the prior device's identity.
    changed = description()
    changed["connection_generation"] = "2"
    store.description(device.name, changed)
    store.update(device.name, "angles", angles(generation=2))
    assert store.snapshot(session)[0]["device_info"] is None
