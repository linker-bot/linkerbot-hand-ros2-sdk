import threading
import time
from types import SimpleNamespace

import linkerbot_hand_ros.angle_echo_test as angle_echo_module
import pytest
from linkerbot_hand import (
    CommandStage,
    DataOrigin,
    DeviceConfig,
    PollingPlan,
)
from linkerbot_hand_ros.angle_echo_test import AngleEchoTest


class Device:
    def __init__(self):
        self.generation = 1
        self.sequence = 1
        self.values = (123, 124)
        self.sent = []
        self.plans = []
        self.valid = True
        self.fail = False
        self.update = True
        self.supported = True
        self.stale = False
        self.release = threading.Event()
        self.release.set()

    def _get_profile(self):
        return SimpleNamespace(
            command=lambda _: SimpleNamespace(
                returns_current_state=self.supported,
                channels=("thumb", "index"),
                range_for=lambda _: SimpleNamespace(minimum=0, maximum=100000),
            )
        )

    def get_health(self):
        return SimpleNamespace(
            pending_commands=0,
            connected=True,
            channels=(
                SimpleNamespace(
                    channel="angles",
                    data_age=SimpleNamespace(
                        valid=self.valid,
                        stale=self.stale,
                        within_declared_range=True,
                        connection_generation=self.generation,
                        sequence=self.sequence,
                        origin=DataOrigin.DEVICE_COMMAND_FEEDBACK,
                    ),
                ),
            ),
        )

    def get_snapshot(self):
        return SimpleNamespace(
            connection_generation=self.generation,
            angles=SimpleNamespace(
                raw=self.values,
                meta=SimpleNamespace(
                    valid=self.valid,
                    stale=self.stale,
                    within_declared_range=True,
                    connection_generation=self.generation,
                    sequence=self.sequence,
                    origin=DataOrigin.DEVICE_COMMAND_FEEDBACK,
                ),
            ),
        )

    def start_polling(self, plan):
        self.plans.append(plan)

    def set_angles(self, values):
        self.sent.append(values)

        def wait(timeout):
            assert self.release.wait(timeout)
            if self.update:
                self.sequence += 1
                self.values = tuple(x + 1 for x in self.values)
            return CommandStage.FAILED if self.fail else CommandStage.ACKNOWLEDGED

        return SimpleNamespace(wait=wait, done=True)


def configuration():
    return SimpleNamespace(
        polling_plan=PollingPlan(angles_hz=1000, force_hz=30),
        device_config=DeviceConfig(command_rate_hz=500),
    )


def wait_until(predicate):
    deadline = time.monotonic() + 1
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.001)


def test_cached_pose_is_coherent_without_a_second_health_or_snapshot_read():
    device = Device()
    angle = device.get_snapshot().angles
    angle._source = SimpleNamespace(meta=angle.meta)
    device.get_cached_angles = lambda: angle
    device.get_snapshot = device.get_health = lambda: pytest.fail("redundant read")
    assert AngleEchoTest._pose(device) == (1, angle)
    with pytest.raises(RuntimeError):
        AngleEchoTest._pose(device, 1, angle.meta.sequence)
    with pytest.raises(RuntimeError):
        AngleEchoTest._pose(device, 2)
    angle.meta.within_declared_range = False
    with pytest.raises(RuntimeError):
        AngleEchoTest._pose(device)
    device.get_cached_angles = lambda: None
    with pytest.raises(RuntimeError):
        AngleEchoTest._pose(device)


def test_echo_holds_initial_pose_until_explicit_restart_and_preserves_polling():
    device = Device()
    worker = AngleEchoTest()
    config = configuration()
    worker.start(device, config)
    try:
        wait_until(lambda: len(device.sent) >= 4)
        worker.renew()
    finally:
        worker.stop()
    assert len(device.sent) >= 4 and set(device.sent) == {(123, 124)}
    restart_pose = device.values
    count = len(device.sent)
    worker.start(device, config)
    try:
        wait_until(lambda: len(device.sent) >= count + 3)
    finally:
        worker.stop()
    assert restart_pose != (123, 124)
    assert set(device.sent[count:]) == {restart_pose}
    assert not device.plans  # Preserve the existing ADAPTIVE query fallback.
    count = len(device.sent)
    time.sleep(0.01)
    assert len(device.sent) == count
    assert worker.status()["angle_echo_test.running"] == "false"


def test_echo_preserves_cancellation_during_initial_pose(monkeypatch):
    worker = AngleEchoTest()
    device = Device()
    snapshot = device.get_snapshot

    def read():
        worker.cancel()
        return snapshot()

    monkeypatch.setattr(device, "get_snapshot", read)
    with pytest.raises(RuntimeError, match="取消"):
        worker.start(device, configuration())
    assert not worker.enabled and not device.sent


@pytest.mark.parametrize("cause", ["cancel", "lease", "reconnect"])
def test_echo_rechecks_admission_when_pose_read_completes(monkeypatch, cause):
    device = Device()
    worker = AngleEchoTest()
    worker._deadline = time.monotonic() + worker.LEASE_S
    pose = worker._pose

    def read(*args, **kwargs):
        result = pose(*args, **kwargs)
        if cause == "cancel":
            worker.cancel()
        elif cause == "lease":
            worker._deadline = time.monotonic() - 1
        else:
            device.generation += 1
        return result

    monkeypatch.setattr(worker, "_pose", read)
    worker._run(device, configuration(), *worker._pose(device))
    assert not device.sent
    if cause != "cancel":
        assert worker.status()["angle_echo_test.error"]


@pytest.mark.parametrize("angles_hz", [100, 1000])
def test_echo_producer_period_follows_angles_hz(monkeypatch, angles_hz):
    device = Device()
    worker = AngleEchoTest()
    config = configuration()
    config.polling_plan = PollingPlan(angles_hz=angles_hz)
    config.device_config = DeviceConfig(command_rate_hz=250)
    now = 1.0
    waits = []

    def wait(timeout):
        nonlocal now
        waits.append(timeout)
        now += timeout

    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(is_set=lambda: len(device.sent) >= 3, wait=wait)
    worker._run(device, config, *worker._pose(device))

    assert len(device.sent) == 3
    assert waits == pytest.approx([1 / angles_hz] * 2)
    assert not worker.status()["angle_echo_test.error"]


@pytest.mark.parametrize(
    "failure", ["fail", "no_update", "generation", "stale", "lease"]
)
def test_echo_failure_stops_and_heartbeat_cannot_restart(failure):
    device = Device()
    worker = AngleEchoTest()
    worker.start(device, configuration())
    try:
        if failure == "fail":
            device.fail = True
        elif failure == "no_update":
            device.update = False
        elif failure == "generation":
            device.generation += 1
        elif failure == "stale":
            device.stale = True
        else:
            with worker._lock:
                worker._deadline = time.monotonic() - 1
        wait_until(lambda: worker.status()["angle_echo_test.running"] == "false")
        count = len(device.sent)
        time.sleep(0.01)
        assert len(device.sent) == count
        with pytest.raises(RuntimeError):
            worker.renew()
        assert worker.status()["angle_echo_test.error"]
    finally:
        worker.stop()


def test_echo_rejects_unsupported_and_invalid_pose():
    device = Device()
    worker = AngleEchoTest()
    device.supported = False
    with pytest.raises(ValueError):
        worker.start(device, configuration())
    device.supported = True
    device.valid = False
    with pytest.raises(RuntimeError):
        worker.start(device, configuration())
    assert not device.sent


def test_echo_stopping_waits_for_the_single_submitted_command():
    device = Device()
    device.release.clear()
    worker = AngleEchoTest()
    worker.start(device, configuration())
    wait_until(lambda: len(device.sent) == 1)
    stopped = threading.Event()
    errors = []

    def stop():
        try:
            worker.stop()
        except RuntimeError as error:
            errors.append(error)
        finally:
            stopped.set()

    thread = threading.Thread(target=stop)
    thread.start()
    try:
        assert not stopped.wait(0.01)
        assert len(device.sent) == 1
    finally:
        device.release.set()
        thread.join(2.0)
    assert stopped.is_set() and not errors
    assert not worker.enabled
    assert len(device.sent) == 1


def test_low_rate_test_stops_at_lease_expiry_without_waiting_a_long_period():
    worker = AngleEchoTest()
    worker.LEASE_S = 0.02
    device = Device()
    config = configuration()
    config.polling_plan = PollingPlan(angles_hz=0.1)
    started = time.monotonic()
    worker.start(device, config)
    try:
        wait_until(lambda: worker.status()["angle_echo_test.running"] == "false")
        assert time.monotonic() - started < 0.5
        assert len(device.sent) == 1
        assert "续租超时" in worker.status()["angle_echo_test.error"]
    finally:
        worker.stop()


def test_pose_validation_time_is_included_in_the_requested_period(monkeypatch):
    device = Device()
    worker = AngleEchoTest()
    config = configuration()
    config.polling_plan = PollingPlan(angles_hz=1000)
    now = 1.0
    worker.FEEDBACK_INTERVAL_S = 0.0
    original_pose = AngleEchoTest._pose
    waits = []

    def pose(*args, **kwargs):
        nonlocal now
        now += 0.0002
        return original_pose(*args, **kwargs)

    def wait(timeout):
        nonlocal now
        waits.append(timeout)
        now += timeout

    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    monkeypatch.setattr(AngleEchoTest, "_pose", staticmethod(pose))
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(is_set=lambda: len(device.sent) >= 3, wait=wait)
    worker._run(device, config, *worker._pose(device))

    assert len(device.sent) == 3
    assert waits == pytest.approx([0.0008, 0.0008])
    assert not worker.status()["angle_echo_test.error"]


def test_late_ack_does_not_cause_catchup_or_concurrent_commands(monkeypatch):
    device = Device()
    worker = AngleEchoTest()
    now = 1.0
    send_times = []
    submit = device.set_angles

    def set_angles(values):
        nonlocal now
        send_times.append(now)
        handle = submit(values)
        original_wait = handle.wait

        def wait(timeout):
            nonlocal now
            now += 0.003
            return original_wait(timeout)

        handle.wait = wait
        return handle

    monkeypatch.setattr(device, "set_angles", set_angles)
    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(
        is_set=lambda: len(device.sent) >= 3,
        wait=lambda _: pytest.fail("late command must not add another period"),
    )
    worker._run(device, configuration(), *worker._pose(device))
    assert send_times == pytest.approx([1.0, 1.003, 1.006])
    assert not worker.status()["angle_echo_test.error"]


class NativeEvidenceDevice(Device):
    def _get_profile(self):
        profile = super()._get_profile()
        profile.telemetry_channel = lambda _: SimpleNamespace(stale_after_s=0.1)
        return profile

    def get_snapshot(self):
        snapshot = super().get_snapshot()
        snapshot.angles._source = SimpleNamespace(meta=snapshot.angles.meta)
        return snapshot


def test_acknowledged_hold_checks_feedback_periodically_without_retargeting(
    monkeypatch,
):
    device = NativeEvidenceDevice()
    worker = AngleEchoTest()
    now = 1.0
    checks = []
    target = device.get_snapshot().angles

    def feedback():
        checks.append(now)
        return device.get_snapshot().angles

    def submit(sample):
        assert sample is target
        return device.set_angles(sample.raw)

    def delay(seconds):
        nonlocal now
        now += seconds

    device.get_cached_angles = feedback
    device._echo_angles = submit
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(is_set=lambda: len(device.sent) >= 120, wait=delay)
    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    worker._run(device, configuration(), device.generation, target)
    assert worker.status()["angle_echo_test.error"] == ""
    assert len(device.sent) == 120
    assert set(device.sent) == {(123, 124)}
    assert checks == pytest.approx([1.05, 1.10, 1.119], abs=0.0021)


def test_hold_stops_before_another_command_when_drift_exceeds_guard():
    device = Device()
    profile = device._get_profile()
    command = profile.command(None)
    command.range_for = lambda _: SimpleNamespace(minimum=0, maximum=255)
    profile.command = lambda _: command
    device._get_profile = lambda: profile
    worker = AngleEchoTest()
    worker.FEEDBACK_INTERVAL_S = 0.0
    worker.start(device, configuration())
    try:
        wait_until(lambda: not worker._running)
        # The fake advances feedback by one count with each ACK.
        assert device.sent == [(123, 124)] * 8
        assert "偏离" in worker.status()["angle_echo_test.error"]
    finally:
        worker.stop()


def test_hold_stops_on_new_cached_fault_without_polling():
    device = Device()
    worker = AngleEchoTest()
    worker.HEALTH_INTERVAL_S = 0.0
    snapshot = device.get_snapshot
    health = device.get_health

    def current_health():
        status = health()
        age = SimpleNamespace(
            valid=True, stale=False, connection_generation=1, sequence=1
        )
        status.channels += (SimpleNamespace(channel="faults", data_age=age),)
        return status

    def current_snapshot():
        state = snapshot()
        state.fault_statuses = SimpleNamespace(
            meta=SimpleNamespace(sequence=1),
            fault_statuses=(("actuator",) if device.sent else (), ()),
        )
        return state

    device.get_health = current_health
    device.get_snapshot = current_snapshot
    worker.start(device, configuration())
    try:
        wait_until(lambda: not worker._running)
        assert len(device.sent) == 1
        assert "关节故障" in worker.status()["angle_echo_test.error"]
        assert not device.plans
    finally:
        worker.stop()


def test_new_ack_sample_checks_acquisition_evidence_without_full_health(monkeypatch):
    device = NativeEvidenceDevice()
    device.sequence = 2
    monkeypatch.setattr(
        device, "get_health", lambda: pytest.fail("full health rebuilt for fresh ACK")
    )
    generation, angle = AngleEchoTest._pose(device, 1, 1, fresh_since=time.monotonic())
    assert generation == 1 and angle.meta.sequence == 2


def test_after_a_long_pause_full_health_staleness_is_checked():
    device = NativeEvidenceDevice()
    device.sequence = 2
    device.stale = True
    with pytest.raises(RuntimeError, match="过期"):
        AngleEchoTest._pose(device, 1, 1, fresh_since=time.monotonic() - 1)


def test_pose_retries_a_healthy_query_update_between_snapshot_and_health():
    device = Device()
    original = device.get_health
    calls = 0

    def health():
        nonlocal calls
        calls += 1
        if calls == 1:
            device.sequence += 1
            device.values = (130, 131)
        return original()

    device.get_health = health
    generation, angle = AngleEchoTest._pose(device)
    assert generation == 1 and angle.raw == (130, 131)
    assert angle.meta.sequence == 2 and calls == 2
    assert not device.sent


def test_pose_retry_is_bounded_when_queries_keep_advancing():
    device = Device()
    original = device.get_health
    calls = 0

    def health():
        nonlocal calls
        calls += 1
        device.sequence += 1
        return original()

    device.get_health = health
    with pytest.raises(RuntimeError, match="持续不同步"):
        AngleEchoTest._pose(device)
    assert calls == 3 and not device.sent


@pytest.mark.parametrize(
    "failure", ["invalid", "stale", "origin", "generation", "offline"]
)
def test_pose_retry_preserves_unhealthy_and_reconnect_checks(failure):
    device = Device()
    original = device.get_health

    def health():
        device.sequence += 1
        result = original()
        age = result.channels[0].data_age
        if failure == "invalid":
            age.valid = False
        elif failure == "stale":
            age.stale = True
        elif failure == "origin":
            age.origin = DataOrigin.NONE
        elif failure == "generation":
            age.connection_generation += 1
        else:
            result.connected = False
        return result

    device.get_health = health
    with pytest.raises(RuntimeError, match="收发测试已停止"):
        AngleEchoTest._pose(device)
    assert device.sequence == 2 and not device.sent


@pytest.mark.parametrize(
    "fault", ["valid", "within_declared_range", "origin", "generation", "sequence"]
)
def test_fast_pose_path_preserves_acquisition_guards(fault):
    device = NativeEvidenceDevice()
    device.sequence = 2
    original = device.get_snapshot

    def snapshot():
        view = original()
        if fault == "generation":
            view.connection_generation = 2
        elif fault == "sequence":
            view.angles.meta.sequence = 1
        else:
            setattr(
                view.angles.meta,
                fault,
                DataOrigin.NONE if fault == "origin" else False,
            )
        return view

    device.get_snapshot = snapshot
    with pytest.raises(RuntimeError):
        AngleEchoTest._pose(device, 1, 1, fresh_since=time.monotonic())


def test_small_wakeup_lateness_does_not_accumulate(monkeypatch):
    device = Device()
    worker = AngleEchoTest()
    now = 1.0
    send_times = []
    waits = []
    submit = device.set_angles

    def set_angles(values):
        send_times.append(now)
        return submit(values)

    def wait(timeout):
        nonlocal now
        waits.append(timeout)
        now += timeout + 0.0001  # Normal scheduler wake-up latency.

    monkeypatch.setattr(device, "set_angles", set_angles)
    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(is_set=lambda: len(device.sent) >= 3, wait=wait)
    worker._run(device, configuration(), *worker._pose(device))
    assert send_times == pytest.approx([1.0, 1.0011, 1.0021])
    assert waits == pytest.approx([0.001, 0.0009])
    assert not worker.status()["angle_echo_test.error"]


@pytest.mark.parametrize(
    ("hz", "delay", "count", "expected"),
    [
        (1000, 0.0009, 4, [0.001, 0.0001, 0.001]),
        (1000, 0.0023, 5, [0.001, 0.0007]),
        (1000, 0.0041, 4, [0.001] * 3),
        (100, 0.007, 4, [0.01] * 3),
    ],
)
def test_echo_recovers_short_delays_and_discards_long_pauses(
    monkeypatch, hz, delay, count, expected
):
    device = Device()
    worker = AngleEchoTest()
    config = configuration()
    config.polling_plan = PollingPlan(angles_hz=hz)
    now = 1.0
    waits = []

    def wait(timeout):
        nonlocal now
        waits.append(timeout)
        now += timeout + (delay if len(waits) == 1 else 0)

    monkeypatch.setattr(
        angle_echo_module, "time", SimpleNamespace(monotonic=lambda: now)
    )
    worker._deadline = now + worker.LEASE_S
    worker._stop = SimpleNamespace(is_set=lambda: len(device.sent) >= count, wait=wait)
    worker._run(device, config, *worker._pose(device))
    assert waits == pytest.approx(expected)
    assert not worker.status()["angle_echo_test.error"]


class DispatchedDevice(NativeEvidenceDevice):
    """Separate successful transmission from asynchronous command feedback."""

    def __init__(self):
        super().__init__()
        self.reply = threading.Event()
        self.origin = DataOrigin.DEVICE_RESPONSE
        self.return_feedback = True
        self.waiting = threading.Event()

    def get_snapshot(self):
        view = super().get_snapshot()
        view.angles._source.meta.origin = self.origin
        return view

    def get_health(self):
        health = super().get_health()
        health.channels[0].data_age.origin = self.origin
        return health

    def set_angles(self, values):
        from linkerbot_hand import AckSupport

        self.sent.append(values)
        return SimpleNamespace(
            wait=lambda timeout: CommandStage.DISPATCHED,
            done=True,
            ack_support=AckSupport.UNSUPPORTED,
        )

    def wait_for_snapshot(self, previous, timeout):
        self.waiting.set()
        if self.reply.wait(timeout):
            self.reply.clear()
            self.sequence += 1
            self.origin = (
                DataOrigin.DEVICE_COMMAND_FEEDBACK
                if self.return_feedback
                else DataOrigin.DEVICE_RESPONSE
            )
        return self.get_snapshot()


def test_dispatched_without_reply_does_not_complete_or_send_another_target():
    device = DispatchedDevice()
    worker = AngleEchoTest()
    worker.start(device, configuration())
    try:
        assert device.waiting.wait(1)
        time.sleep(0.025)
        assert len(device.sent) == 1
        assert worker.status()["angle_echo_test.completed"] == "0"
        device.reply.set()
        wait_until(lambda: len(device.sent) == 2)
        time.sleep(0.025)
        assert len(device.sent) == 2
        assert worker.status()["angle_echo_test.completed"] == "1"
    finally:
        worker.stop()
    assert not worker.status()["angle_echo_test.error"]


@pytest.mark.parametrize(
    "failure", ["missing", "query", "reconnect", "lease", "invalid"]
)
def test_dispatched_feedback_checks_timeout_origin_generation_lease_and_validity(
    failure,
):
    device = DispatchedDevice()
    worker = AngleEchoTest()
    config = configuration()
    config.device_config = DeviceConfig(shutdown_timeout_s=0.08)
    worker.start(device, config)
    try:
        assert device.waiting.wait(1)
        if failure == "query":
            device.return_feedback = False
            device.reply.set()
        elif failure == "reconnect":
            device.generation += 1
            device.reply.set()
        elif failure == "lease":
            with worker._lock:
                worker._deadline = time.monotonic() - 1
        elif failure == "invalid":
            device.valid = False
            device.reply.set()
        wait_until(lambda: worker.status()["angle_echo_test.running"] == "false")
        assert len(device.sent) == 1
        assert worker.status()["angle_echo_test.completed"] == "0"
        assert worker.status()["angle_echo_test.error"]
    finally:
        worker.stop()


@pytest.mark.parametrize("expired", ["lease", "reply"])
def test_dispatched_reply_observed_after_deadline_is_not_counted(monkeypatch, expired):
    device = DispatchedDevice()
    device.sequence = 2
    device.origin = DataOrigin.DEVICE_COMMAND_FEEDBACK
    worker = AngleEchoTest()
    worker._deadline = time.monotonic() + (10 if expired == "reply" else -1)
    if expired == "reply":
        ticks = iter((1.0, 2.0))
        monkeypatch.setattr(
            angle_echo_module, "time", SimpleNamespace(monotonic=lambda: next(ticks))
        )
    with pytest.raises(RuntimeError, match="续租超时|未收到"):
        worker._wait_for_feedback(device, 1, 1, time.monotonic(), 0.01)
    assert worker.status()["angle_echo_test.completed"] == "0"
