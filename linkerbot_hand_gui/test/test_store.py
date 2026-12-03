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


def capabilities():
    names = ["thumb_flex", "thumb_abd", "index", "middle", "ring", "pinky"]
    raw_range = {"minimum": 0, "maximum": 255, "integer_only": True}
    return {
        "revision": "test",
        "identity": {"model": "L6", "side": "left", "verified": True},
        "joints": [{"name": name, "raw_angle_range": raw_range} for name in names],
        "commands": [
            {
                "semantic": "angles",
                "channel_names": names,
                "raw_ranges": [raw_range] * 6,
            }
        ],
        "telemetry": [{"semantic": "angles", "stale_after_s": 0.5}],
    }


def angles(sequence=1, generation=1, origin=1):
    return {
        "joint_names": [joint["name"] for joint in capabilities()["joints"]],
        "raw": [10.0, 20.0, 30.0, 40.0, 50.0, 60.0],
        "meta": {
            "sequence": str(sequence),
            "connection_generation": str(generation),
            "valid": True,
            "stale": False,
            "age_s": 0.0,
            "origin": origin,
            "within_declared_range": True,
        },
    }


@pytest.fixture
def rig():
    now = [100.0]
    store = StateStore(clock=lambda: now[0])
    client = Client()
    device = store.add("/left/hand", client)
    store.capabilities(device.name, capabilities())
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


def test_lease_preserves_only_accepted_targets_then_expires(rig):
    store, device, client, session, now = rig
    store.operate(session, request(device, 1, value=101))
    now[0] += 0.1
    store.operate(session, request(device, 2, index=2, value=103))
    assert client.calls[-1] == [101, 20, 103, 40, 50, 60]
    now[0] += 3.1
    store.update(device.name, "angles", angles(2))
    store.operate(session, request(device, 3, index=2, value=104))
    assert client.calls[-1] == [10, 20, 104, 40, 50, 60]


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


@pytest.mark.parametrize("origin", [0, 5])
def test_command_cache_is_not_current_feedback(rig, origin):
    store, device, client, session, _ = rig
    store.update(device.name, "angles", angles(2, origin=origin))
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
    cached["meta"]["age_s"] = 0.2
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
    store.update(device.name, "angles", angles(1, generation=2))
    with pytest.raises(RequestError, match="连接已变化"):
        store.operate(session, old)
    store.update(device.name, "angles", angles(100, generation=1))
    assert device.generation == "2"
    different = deepcopy(capabilities())
    different["identity"]["side"] = "right"
    store.capabilities(device.name, different)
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
    device.samples["angles"].payload["joint_names"].reverse()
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
    caps = capabilities()
    caps["telemetry"][0]["stale_after_s"] = 0.033
    store.capabilities(device.name, caps)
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
    store.capabilities(second.name, capabilities())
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
    assert not view["ready"]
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
    assert not store.snapshot(session)[0]["ready"]
    store.update(device.name, "angles", angles(sequence=2))
    assert store.snapshot(session)[0]["ready"]
    assert calls == [(False, False), (True, True)]
    assert client.calls == []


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


def test_frequency_update_passes_validated_rates_without_motion(rig):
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
            angles_hz=75,
            force_hz=20,
        ),
    )
    assert received == [(True, True, {"angles_hz": 75.0, "force_hz": 20.0})]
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
    device.capabilities["operations"] = {"enable": True, "disable": True}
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
    device.capabilities["operations"] = {"disable": True}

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
