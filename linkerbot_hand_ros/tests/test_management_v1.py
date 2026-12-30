"""Management worker and service contracts for HandDevice 1.0."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace

import pytest
import rclpy
from fakes_v1 import DeviceBuilder
from linkerbot_hand import (
    CommandSemantic,
    ErrorCode,
    HandDevice,
    LifecycleError,
    TimeoutError,
)
from linkerbot_hand_ros.admin_worker import AdminWorker
from linkerbot_hand_ros.command_router import DiscreteOperation
from linkerbot_hand_ros.node import LinkerbotHandNode
from rclpy.parameter import Parameter

from linkerbot_hand_msgs.srv import (
    ForceSetAngles,
    GetDeviceInfo,
    Recover,
    SetRawValues,
    SubmitCommand,
)


@pytest.fixture
def active_node(request):
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        if hasattr(request, "param"):
            result = node.set_parameters_atomically(
                [
                    Parameter("model", value=request.param),
                    Parameter("side", value="right"),
                ]
            )
            assert result.successful, result.reason
        node.trigger_configure()
        node.trigger_activate()
        yield node, builder
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_device_info_read_runs_on_admin_worker(active_node):
    node, builder = active_node
    response = node._interfaces.management._get_device_info(
        GetDeviceInfo.Request(timeout_s=0.2),
        GetDeviceInfo.Response(),
    )

    assert response.success
    assert response.info.model == "L6"
    assert builder.latest_runtime.device_info_threads == ["linkerbot_hand-admin"]
    assert threading.current_thread().name != "linkerbot_hand-admin"


def test_services_report_not_ready_once_the_gate_closes(active_node):
    node, builder = active_node
    interfaces = node._interfaces
    interfaces._gate.close(0.5)

    # Raising here would skip the response rclpy sends after the callback returns
    # and end spin(), so a closed gate must answer instead.
    read = interfaces.management._get_device_info(
        GetDeviceInfo.Request(timeout_s=0.2),
        GetDeviceInfo.Response(),
    )
    submitted = interfaces.management._submit_discrete(
        DiscreteOperation.CLEAR_FAULTS,
        SubmitCommand.Request(),
        SubmitCommand.Response(),
    )

    assert not read.success
    assert read.error_code == ErrorCode.DEVICE_NOT_READY.value
    assert not submitted.accepted
    assert submitted.error_code == ErrorCode.DEVICE_NOT_READY.value
    assert builder.latest_runtime.device_info_threads == []
    assert builder.latest_runtime.operations == []


def test_recover_service_preserves_stable_error_fields(active_node):
    node, builder = active_node
    success = node._interfaces.management._recover(
        Recover.Request(timeout_s=0.2),
        Recover.Response(),
    )
    too_long = node._interfaces.management._recover(
        Recover.Request(timeout_s=1.9),
        Recover.Response(),
    )

    assert success.success
    assert builder.latest_runtime.recover_count == 1
    assert not too_long.success
    assert too_long.error_code == ErrorCode.VALIDATION.value


def test_discrete_service_returns_at_sdk_acceptance(active_node):
    node, builder = active_node
    assert node.resolve_service_name("~/force_set_angles") not in {
        name for name, _ in node.get_service_names_and_types()
    }
    response = node._interfaces.management._submit_discrete(
        DiscreteOperation.CLEAR_FAULTS,
        SubmitCommand.Request(),
        SubmitCommand.Response(),
    )

    assert response.accepted
    assert response.command_id > 0
    assert builder.latest_runtime.operations == ["clear_faults"]


@pytest.mark.parametrize("active_node", ["o30"], indirect=True)
def test_o30_fault_services_validate_before_submitting_and_track_one_handle(
    active_node, monkeypatch
):
    node, builder = active_node
    services = {name for name, _ in node.get_service_names_and_types()}
    supported = hasattr(HandDevice, "force_set_angles")
    for name in ("clear_faults", "force_set_angles"):
        assert (node.resolve_service_name(f"~/{name}") in services) == supported
    if not supported:  # Previous SDK lacks both O30 operations.
        return

    management = node._interfaces.management
    runtime = builder.latest_runtime
    node._interfaces._status_worker.stop(1.0)

    def submit(representation, value, sequence):
        return management._force_set_angles(
            ForceSetAngles.Request(
                user_sequence=sequence,
                representation=representation,
                values=[value] * 20,
            ),
            ForceSetAngles.Response(),
        )

    raw = ForceSetAngles.Request.REPRESENTATION_RAW
    percent = ForceSetAngles.Request.REPRESENTATION_PERCENT
    for mode, value in ((0, 20.0), (raw, 1.5), (percent, 101.0)):
        response = submit(mode, value, 1)
        assert not response.accepted
        assert response.error_code == ErrorCode.VALIDATION.value
    assert not runtime.operations

    clear = management._submit_discrete(
        DiscreteOperation.CLEAR_FAULTS,
        SubmitCommand.Request(),
        SubmitCommand.Response(),
    )
    target = submit(raw, 130.0, 2)
    mapped = submit(percent, 0.0, 3)
    assert clear.accepted and target.accepted and mapped.accepted
    assert runtime.operations == [
        "clear_faults",
        "force_set_angles",
        "force_set_angles",
    ]
    assert not runtime.submissions
    assert runtime.operation_values[1] == (130,) * 20
    assert all(type(v) is int for v in runtime.operation_values[1])
    assert runtime.operation_values[2] == tuple(
        joint.percent_mapping.raw_at_zero for joint in runtime.capabilities.joints
    )
    messages = []
    with monkeypatch.context() as patch:
        patch.setattr(
            node._interfaces.commands,
            "_status_publisher",
            SimpleNamespace(publish=messages.append),
        )
        node._publish_command_status()
    statuses = [status for batch in messages for status in batch.statuses]
    assert [(s.command_id, s.user_sequence) for s in statuses] == [
        (clear.command_id, 0),
        (target.command_id, 2),
        (mapped.command_id, 3),
    ]
    assert all(s.client_id == 0 and s.stage == s.STAGE_ACKNOWLEDGED for s in statuses)


def test_o6_save_parameters_service_tracks_acknowledged_operation(monkeypatch):
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        result = node.set_parameters_atomically(
            [Parameter("model", value="o6"), Parameter("side", value="right")]
        )
        assert result.successful
        node.trigger_configure()
        node.trigger_activate()
        # This test publishes status manually; drain the periodic publisher
        # before submission so it cannot consume the completed operation first.
        node._interfaces._status_worker.stop(1.0)
        assert not node._interfaces._status_worker.active

        response = node._interfaces.management._submit_discrete(
            DiscreteOperation.SAVE_PARAMETERS,
            SubmitCommand.Request(),
            SubmitCommand.Response(),
        )
        messages = []
        with monkeypatch.context() as patch:
            patch.setattr(
                node._interfaces.commands,
                "_status_publisher",
                SimpleNamespace(publish=messages.append),
            )
            node._publish_command_status()

        assert response.accepted
        assert builder.latest_runtime.operations == ["save_parameters"]
        assert len(messages) == 1
        assert len(messages[0].statuses) == 1
        status = messages[0].statuses[0]
        assert status.stage == status.STAGE_ACKNOWLEDGED
        assert status.ack_support == status.ACK_SUPPORTED
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize(
    "name, semantic",
    [
        ("stall_thresholds", CommandSemantic.STALL_THRESHOLDS),
        ("stall_detection_times", CommandSemantic.STALL_DETECTION_TIMES),
        ("stall_hold_currents", CommandSemantic.STALL_HOLD_CURRENTS),
    ],
)
@pytest.mark.parametrize("model", ["o6", "l20lite", "o30"])
def test_stall_write_uses_current_semantics_without_waiting(
    name,
    semantic,
    model,
):
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        result = node.set_parameters_atomically(
            [Parameter("model", value=model), Parameter("side", value="right")]
        )
        assert result.successful
        node.trigger_configure()
        node.trigger_activate()
        runtime = builder.latest_runtime
        command = runtime.capabilities.command(semantic)
        assert command is not None
        values = [
            float(command.range_for(index).minimum)
            for index in range(len(command.channels))
        ]

        started = time.monotonic()
        response = node._interfaces.management._set_raw_values(
            name,
            SetRawValues.Request(user_sequence=8, raw=values),
            SetRawValues.Response(),
        )

        assert time.monotonic() - started < 0.05
        assert response.accepted
        assert runtime.submissions[-1] == (
            semantic,
            tuple(int(value) for value in values),
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_admin_worker_timeout_and_bounded_stop():
    worker = AdminWorker(capacity=1, name="admin-test")
    release = threading.Event()
    worker.start()
    try:
        with pytest.raises(TimeoutError):
            worker.call(
                "blocked",
                lambda: release.wait(0.2),
                timeout_s=0.01,
            )
        with pytest.raises(LifecycleError):
            worker.stop(timeout_s=0.01)
    finally:
        release.set()
        worker.stop(timeout_s=0.5)


def test_inactive_management_service_does_not_touch_device():
    rclpy.init()
    builder = DeviceBuilder()
    node = LinkerbotHandNode(device_factory=builder)
    try:
        node.trigger_configure()
        response = node._interfaces.management._get_device_info(
            GetDeviceInfo.Request(timeout_s=0.2),
            GetDeviceInfo.Response(),
        )

        assert not response.success
        assert response.error_code == ErrorCode.DEVICE_NOT_READY.value
        assert builder.runtime_factories[-1].calls == 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
