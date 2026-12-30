"""Leased, synchronous test holding the pose measured at explicit start."""

from __future__ import annotations

import threading
import time

from linkerbot_hand import (
    AckSupport,
    AngleFeedbackPolicy,
    CommandSemantic,
    CommandStage,
    DataOrigin,
    TelemetrySemantic,
)


class AngleEchoTest:
    """Hold one immutable target per lease; never queue a second command.

    The Web owner renews a five-second lease. Failures are latched until an
    explicit stop, so a heartbeat cannot restart a failed hardware test.
    """

    LEASE_S = 5.0
    FEEDBACK_INTERVAL_S = 0.05
    HEALTH_INTERVAL_S = 0.5

    def __init__(self):
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._handle = None
        self.enabled = False
        self._running = False
        self._deadline = 0.0
        self._error = ""
        self._completed = 0
        self._started = 0.0
        self._finished = 0.0

    @staticmethod
    def validate(device, configuration):
        caps = device._get_profile()
        command = caps.command(CommandSemantic.ANGLES)
        if not command or not command.returns_current_state:
            raise ValueError("该设备未声明角度命令返回实测角度，不支持收发测试")
        if configuration.polling_plan.angles_hz <= 0:
            raise ValueError("请先设置大于零的角度频率")
        if configuration.polling_plan.angle_feedback is AngleFeedbackPolicy.QUERY_ONLY:
            raise ValueError("收发测试需要 adaptive 或 command_feedback_only 反馈策略")
        return AngleEchoTest._pose(device)

    @staticmethod
    def _pose(
        device,
        generation=None,
        previous_sequence=None,
        *,
        fresh_since=None,
        snapshot=None,
    ):
        cached = (
            getattr(device, "get_cached_angles", None) if snapshot is None else None
        )
        for attempt in range(3):
            if cached is not None:
                angle = cached()
                native = getattr(getattr(angle, "_source", None), "meta", None)
                current = getattr(native, "connection_generation", None)
            else:
                if snapshot is None or attempt:
                    snapshot = device.get_snapshot()
                angle = snapshot.angles
                current = snapshot.connection_generation
            profile = device._get_profile()
            command = profile.command(CommandSemantic.ANGLES)
            if (
                angle is None
                or current is None
                or (generation is not None and current != generation)
                or (
                    previous_sequence is not None
                    and angle.meta.sequence <= previous_sequence
                )
                or command is None
                or len(angle.raw) != len(command.channels)
                or any(
                    not (bounds := command.range_for(index)).minimum
                    <= value
                    <= bounds.maximum
                    for index, value in enumerate(angle.raw)
                )
            ):
                raise RuntimeError(
                    "实测角度无效、过期、未更新或连接代次变化，收发测试已停止"
                )
            origins = (
                DataOrigin.DEVICE_RESPONSE,
                DataOrigin.DEVICE_COMMAND_FEEDBACK,
                DataOrigin.DEVICE_REPORT,
            )
            if cached is not None or (
                fresh_since is not None and previous_sequence is not None
            ):
                # A newer sequence was acquired AFTER the preceding snapshot read.
                # Its age is bounded by the monotonic time since that read; no need
                # to rebuild every channel's scheduler/transport health per ACK.
                # Retained acquisition evidence is also used by SnapshotPublisher.
                native = getattr(getattr(angle, "_source", None), "meta", None)
                if native is not None and (
                    not native.valid
                    or not native.within_declared_range
                    or native.sequence != angle.meta.sequence
                    or native.connection_generation != current
                    or native.origin not in origins
                ):
                    raise RuntimeError(
                        "实测角度无效、过期、未更新或连接代次变化，收发测试已停止"
                    )
                if cached is not None:
                    # The SDK checked age and connection on this exact sample.
                    return current, angle
                telemetry = (
                    profile.telemetry_channel(TelemetrySemantic.ANGLES)
                    if native is not None
                    else None
                )
                now = time.monotonic()
                if (
                    native is not None
                    and telemetry is not None
                    and fresh_since <= now < fresh_since + telemetry.stale_after_s
                ):
                    # set_angles still enforces the SDK's live connection admission.
                    return current, angle
            health = device.get_health()
            age = next(
                (c.data_age for c in health.channels if c.channel == "angles"), None
            )
            if (
                not health.connected
                or age is None
                or not age.valid
                or age.stale
                or not age.within_declared_range
                or age.connection_generation != current
                or age.origin not in origins
            ):
                raise RuntimeError(
                    "实测角度无效、过期、未更新或连接代次变化，收发测试已停止"
                )
            if age.sequence == angle.meta.sequence:
                return current, angle
            if age.sequence < angle.meta.sequence:
                break
            # A query completed between the two reads. Retry a bounded number
            # of times instead of treating a newer healthy sample as stale.
        raise RuntimeError("实测角度快照与健康状态持续不同步，收发测试已停止")

    @staticmethod
    def _check_health(device):
        """Use existing fault telemetry; never add bus requests to the test."""
        health = device.get_health()
        if not health.connected or getattr(health, "consecutive_errors", 0):
            raise RuntimeError("设备连接或通信异常，收发测试已停止")
        for channel in health.channels:
            if channel.channel != "faults":
                continue
            age = channel.data_age
            if age is not None and age.valid and not age.stale:
                snapshot = device.get_snapshot()
                faults = snapshot.fault_statuses
                if (
                    faults is not None
                    and snapshot.connection_generation == age.connection_generation
                    and faults.meta.sequence >= age.sequence
                    and any(faults.fault_statuses)
                ):
                    raise RuntimeError("检测到关节故障，收发测试已停止")
        return health

    @staticmethod
    def _check_drift(target, actual, command):
        # Match the O30 bench guard (7 counts out of 255), scaling by axis
        # span for devices whose raw angles have different units or offsets.
        for index, (expected, value) in enumerate(
            zip(target.raw, actual.raw, strict=True)
        ):
            bounds = command.range_for(index)
            if abs(value - expected) * 255 > (bounds.maximum - bounds.minimum) * 7:
                raise RuntimeError("实测角度偏离启动姿态，收发测试已停止")

    def start(self, device, configuration):
        self._stop = threading.Event()
        if self._check_health(device).pending_commands:
            raise RuntimeError("仍有待发控制命令，请等待完成后开启测试")
        generation, target = self.validate(device, configuration)
        if self._stop.is_set():
            raise RuntimeError("收发测试启动已取消")
        with self._lock:
            self.enabled = True
            self._running = True
            self._error = ""
            self._completed = 0
            self._started = time.monotonic()
            self._finished = 0.0
            self._deadline = self._started + self.LEASE_S
        self._thread = threading.Thread(
            target=self._run,
            args=(device, configuration, generation, target),
            name="hand-angle-echo-test",
            daemon=True,
        )
        try:
            self._thread.start()
        except BaseException:
            self.enabled = self._running = False
            raise

    def cancel(self):
        """Stop issuing targets after a ROS clock change; never wait in a clock callback."""
        self._stop.set()

    def renew(self):
        with self._lock:
            if (
                not self.enabled
                or not self._running
                or self._stop.is_set()
                or time.monotonic() >= self._deadline
            ):
                raise RuntimeError(
                    self._error or "收发测试已停止，请先关闭开关再重新开启"
                )
            self._deadline = time.monotonic() + self.LEASE_S

    def stop(self, timeout=2.0):
        self._stop.set()
        deadline = time.monotonic() + timeout
        thread = self._thread
        if thread is not None:
            thread.join(max(0, deadline - time.monotonic()))
            if thread.is_alive():
                raise RuntimeError("角度收发测试线程尚未停止")
        handle = self._handle
        if handle is not None and not handle.done:
            handle.wait(max(1e-6, deadline - time.monotonic()))
        self._thread = self._handle = None
        with self._lock:
            self.enabled = self._running = False

    def status(self):
        with self._lock:
            return {
                "angle_echo_test.running": str(self._running).lower(),
                "angle_echo_test.completed": str(self._completed),
                "angle_echo_test.error": self._error,
                "angle_echo_test.achieved_hz": str(
                    self._completed
                    / max(1e-9, (self._finished or time.monotonic()) - self._started)
                )
                if self._started
                else "0",
            }

    def _wait_for_feedback(self, device, generation, sequence, started, timeout):
        """DISPATCHED is not a reply; await new command feedback in the cache."""
        deadline = time.monotonic() + timeout
        snapshot = device.get_snapshot()
        while True:
            if self._stop.is_set():
                return False
            now = time.monotonic()
            with self._lock:
                lease_remaining = self._deadline - now
            if lease_remaining <= 0:
                raise RuntimeError("浏览器续租超时，收发测试已停止")
            remaining = deadline - now
            if remaining <= 0:
                raise RuntimeError("角度命令已发送，但未收到新的实测角度回传")
            if snapshot.connection_generation != generation:
                raise RuntimeError("连接代次变化，收发测试已停止")
            angle = snapshot.angles
            native = getattr(getattr(angle, "_source", None), "meta", None)
            if (
                angle is not None
                and angle.meta.sequence > sequence
                and native is not None
                and native.origin is DataOrigin.DEVICE_COMMAND_FEEDBACK
            ):
                # Reuse the same freshness/range checks as the acknowledged path.
                _, checked = self._pose(
                    device, generation, sequence, fresh_since=started, snapshot=snapshot
                )
                if checked._source.meta.origin is DataOrigin.DEVICE_COMMAND_FEEDBACK:
                    return checked
            # A short bounded wait permits stop/lease handling without busy polling.
            snapshot = device.wait_for_snapshot(
                snapshot, min(remaining, lease_remaining, 0.02)
            )

    def _run(self, device, configuration, generation, target):
        plan = configuration.polling_plan
        period = 1 / plan.angles_hz
        # Keep at most three overdue periods after advancing the clock.
        # A long pause must not produce a burst, even at low test rates.
        max_lag = min(4 * period, 0.005)
        due = time.monotonic()
        sequence = target.meta.sequence
        observed_at = self._started or due
        pending_feedback = False
        check_health_at = observed_at + self.HEALTH_INTERVAL_S
        submit = getattr(device, "_echo_angles", None)
        try:
            command = device._get_profile().command(CommandSemantic.ANGLES)
            needs_cursor = (
                getattr(command, "ack_support", None) is AckSupport.UNSUPPORTED
            )
            while not self._stop.is_set():
                with self._lock:
                    if time.monotonic() >= self._deadline:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                # Pose validation belongs to this period, not between periods.
                started = time.monotonic()
                due = (started if started - due > max_lag else due) + period
                if started >= check_health_at:
                    self._check_health(device)
                    check_health_at = started + self.HEALTH_INTERVAL_S
                # The feedback cursor can advance; the command target cannot.
                # Without a matched ACK, take a fresh cursor before *each* send.
                if needs_cursor or started - observed_at >= self.FEEDBACK_INTERVAL_S:
                    _, actual = self._pose(
                        device,
                        generation,
                        sequence if pending_feedback else None,
                        fresh_since=observed_at,
                    )
                    self._check_drift(target, actual, command)
                    sequence = actual.meta.sequence
                    observed_at = started
                    pending_feedback = False
                # Recheck cancellation and lease after a potentially slow read.
                # New SDKs check the generation inside command admission.
                if (
                    submit is None
                    and device.get_snapshot().connection_generation != generation
                ):
                    raise RuntimeError("连接代次变化，收发测试已停止")
                with self._lock:
                    if time.monotonic() >= self._deadline:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                    if self._stop.is_set():
                        break
                    self._handle = (
                        submit(target) if submit else device.set_angles(target.raw)
                    )
                stage = self._handle.wait(
                    timeout=configuration.device_config.shutdown_timeout_s
                )
                if (
                    stage is CommandStage.DISPATCHED
                    and self._handle.ack_support is AckSupport.UNSUPPORTED
                ):
                    needs_cursor = True
                    actual = self._wait_for_feedback(
                        device,
                        generation,
                        sequence,
                        started,
                        configuration.device_config.shutdown_timeout_s,
                    )
                    if not actual:
                        break
                    self._check_drift(target, actual, command)
                    sequence = actual.meta.sequence
                    observed_at = started
                elif stage is CommandStage.ACKNOWLEDGED:
                    pending_feedback = True
                else:
                    raise RuntimeError(f"角度命令未确认: {stage.value}")
                with self._lock:
                    self._completed += 1
                # Only shorten the wait after confirmation. No queued sends.
                while not self._stop.is_set():
                    now = time.monotonic()
                    with self._lock:
                        lease_remaining = self._deadline - now
                    if lease_remaining <= 0:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                    remaining = due - now
                    if remaining <= 0:
                        break
                    self._stop.wait(min(remaining, lease_remaining))
        except Exception as error:  # noqa: BLE001 - worker reports and stops, never retries
            with self._lock:
                self._error = str(error)
        finally:
            # Check the last partial interval even when stopped between ticks.
            try:
                if pending_feedback:
                    _, actual = self._pose(
                        device, generation, sequence, fresh_since=observed_at
                    )
                    self._check_drift(target, actual, command)
            except Exception as error:  # noqa: BLE001 - retain a truthful final result
                with self._lock:
                    self._error = self._error or str(error)
            with self._lock:
                self._running = False
                self._finished = time.monotonic()
