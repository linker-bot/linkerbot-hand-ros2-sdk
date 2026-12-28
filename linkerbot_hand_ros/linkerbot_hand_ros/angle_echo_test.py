"""Explicit, leased current-pose test composed from public SDK operations."""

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
    """One command at a time; never replay an initial or queued trajectory.

    The Web owner renews a five-second lease. Failures are latched until an
    explicit stop, so a heartbeat cannot restart a failed hardware test.
    """

    LEASE_S = 5.0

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
        AngleEchoTest._pose(device)

    @staticmethod
    def _pose(
        device,
        generation=None,
        previous_sequence=None,
        *,
        fresh_since=None,
        snapshot=None,
    ):
        for attempt in range(3):
            if snapshot is None or attempt:
                snapshot = device.get_snapshot()
            angle = snapshot.angles
            profile = device._get_profile()
            command = profile.command(CommandSemantic.ANGLES)
            if (
                angle is None
                or (
                    generation is not None
                    and snapshot.connection_generation != generation
                )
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
            if fresh_since is not None and previous_sequence is not None:
                # A newer sequence was acquired AFTER the preceding snapshot read.
                # Its age is bounded by the monotonic time since that read; no need
                # to rebuild every channel's scheduler/transport health per ACK.
                # Retained acquisition evidence is also used by SnapshotPublisher.
                native = getattr(getattr(angle, "_source", None), "meta", None)
                telemetry = (
                    profile.telemetry_channel(TelemetrySemantic.ANGLES)
                    if native is not None
                    else None
                )
                now = time.monotonic()
                if native is not None and (
                    not native.valid
                    or not native.within_declared_range
                    or native.sequence != angle.meta.sequence
                    or native.connection_generation != snapshot.connection_generation
                    or native.origin not in origins
                ):
                    raise RuntimeError(
                        "实测角度无效、过期、未更新或连接代次变化，收发测试已停止"
                    )
                if (
                    native is not None
                    and telemetry is not None
                    and fresh_since <= now < fresh_since + telemetry.stale_after_s
                ):
                    # set_angles still enforces the SDK's live connection admission.
                    return snapshot.connection_generation, angle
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
                or age.connection_generation != snapshot.connection_generation
                or age.origin not in origins
            ):
                raise RuntimeError(
                    "实测角度无效、过期、未更新或连接代次变化，收发测试已停止"
                )
            if age.sequence == angle.meta.sequence:
                return snapshot.connection_generation, angle
            if age.sequence < angle.meta.sequence:
                break
            # A query completed between the two reads. Retry a bounded number
            # of times instead of treating a newer healthy sample as stale.
        raise RuntimeError("实测角度快照与健康状态持续不同步，收发测试已停止")

    def start(self, device, configuration):
        self._stop = threading.Event()
        self.validate(device, configuration)
        if device.get_health().pending_commands:
            raise RuntimeError("仍有待发控制命令，请等待完成后开启测试")
        generation, _ = self._pose(device)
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
            args=(device, configuration, generation),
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
                    return True
            # A short bounded wait permits stop/lease handling without busy polling.
            snapshot = device.wait_for_snapshot(
                snapshot, min(remaining, lease_remaining, 0.02)
            )

    def _run(self, device, configuration, generation):
        plan = configuration.polling_plan
        period = 1 / plan.angles_hz
        slack = min(period / 2, 0.00025)
        due = time.monotonic()
        sequence = None
        observed_at = None
        try:
            while not self._stop.is_set():
                with self._lock:
                    if time.monotonic() >= self._deadline:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                # Pose validation belongs to this period, not between periods.
                started = time.monotonic()
                late = started - due
                correction = min(late, slack) if 0 <= late <= period else 0
                due = started + period - correction
                _, angle = self._pose(
                    device, generation, sequence, fresh_since=observed_at
                )
                # The pose read can cross cancellation, lease expiry or a
                # reconnect. Admit only this nonblocking submission; the clock
                # callback just sets the event and never waits for I/O.
                current = device.get_snapshot().connection_generation
                with self._lock:
                    if current != generation:
                        raise RuntimeError("连接代次变化，收发测试已停止")
                    if time.monotonic() >= self._deadline:
                        raise RuntimeError("浏览器续租超时，收发测试已停止")
                    if self._stop.is_set():
                        break
                    self._handle = device.set_angles(angle.raw)
                stage = self._handle.wait(
                    timeout=configuration.device_config.shutdown_timeout_s
                )
                if (
                    stage is CommandStage.DISPATCHED
                    and self._handle.ack_support is AckSupport.UNSUPPORTED
                ):
                    if not self._wait_for_feedback(
                        device,
                        generation,
                        angle.meta.sequence,
                        started,
                        configuration.device_config.shutdown_timeout_s,
                    ):
                        break
                elif stage is not CommandStage.ACKNOWLEDGED:
                    raise RuntimeError(f"角度命令未确认: {stage.value}")
                sequence = angle.meta.sequence
                observed_at = started
                with self._lock:
                    self._completed += 1
                # Match SDK wake-up slack: correct small drift, drop long delays.
                # Never queue a target or shorten a period below period - slack.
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
            # The next iteration checks freshness before each new command;
            # verify the final ACK as well when stopping between iterations.
            try:
                if (
                    sequence is not None
                    and self._handle is not None
                    and self._handle.done
                ):
                    self._pose(device, generation, sequence, fresh_since=observed_at)
            except Exception as error:  # noqa: BLE001 - retain a truthful final result
                with self._lock:
                    self._error = self._error or str(error)
            with self._lock:
                self._running = False
                self._finished = time.monotonic()
