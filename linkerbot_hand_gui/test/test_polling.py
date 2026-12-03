"""Polling rate snapshots and teardown do not resurrect stale configurations."""

import threading
from types import SimpleNamespace

import pytest
from linkerbot_hand_gui.ros_bridge import RosBridge, remember_rates


def test_enabled_group_replaces_old_configuration_including_zeros():
    saved = {"angles_hz": 50, "force_hz": 30, "force_ft_hz": 7}
    remember_rates(saved, {"angles_hz": 0, "force_hz": 0, "force_fn_hz": 12})
    assert saved["angles_hz"] == 50
    assert saved["force_hz"] == saved["force_ft_hz"] == 0
    assert saved["force_fn_hz"] == 12
    remember_rates(saved, {"angles_hz": 0, "force_hz": 0})
    assert saved["force_fn_hz"] == 12  # Entire group off: retain its last plan.


def test_removed_binding_cannot_send_a_late_parameter_request():
    binding = SimpleNamespace(closed=True, settings_lock=threading.Lock())
    with pytest.raises(RuntimeError, match="连接已关闭"):
        RosBridge._call_parameters(binding, None, None)


def test_parameter_observation_started_before_switch_cannot_overwrite_it():
    from concurrent.futures import Future

    from linkerbot_hand_gui.ros_bridge import Binding
    from linkerbot_hand_gui.store import StateStore

    future = Future()
    binding = Binding("test", None)
    binding.declared_parameters = frozenset()
    binding.parameters = SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda _: future
    )
    store = StateStore()
    device = store.add("/test", None)
    device.connection = {"angles_hz": 0, "force_hz": 0}
    bridge = SimpleNamespace(bindings={"/test": binding}, store=store)
    RosBridge._read_parameters(bridge, "/test", binding)
    assert binding.pending is future
    binding.settings_revision += 1
    future.set_result(SimpleNamespace(values=[]))
    assert device.connection == {"angles_hz": 0, "force_hz": 0}
    assert not binding.resume_rates


def test_removal_unblocks_parameter_wait_without_waiting_for_executor():
    from concurrent.futures import Future, ThreadPoolExecutor

    future = Future()
    sent = threading.Event()
    binding = SimpleNamespace(closed=False, settings_lock=threading.Lock())

    def call(_):
        sent.set()
        return future

    removed = []
    client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=call,
        remove_pending_request=removed.append,
    )
    with ThreadPoolExecutor(max_workers=1) as worker:
        operation = worker.submit(RosBridge._call_parameters, binding, client, None)
        assert sent.wait(1)
        with binding.settings_lock:
            binding.closed = True
        with pytest.raises(RuntimeError):
            operation.result(timeout=0.5)
    assert future.cancelled()
    assert removed == [future]


def test_diagnostics_are_routed_to_exact_driver_endpoint_only():
    from linkerbot_hand_gui.store import StateStore

    store = StateStore()
    a = store.add("/left/hand", None)
    b = store.add("/right/hand", None)
    bridge = SimpleNamespace(store=store, bindings={a.name: None, b.name: None})
    status = SimpleNamespace(
        name="/left/hand: hand_driver",
        level=0,
        message="operational",
        values=[SimpleNamespace(key="transport_tx_frames", value="123")],
    )
    RosBridge._diagnostics(bridge, SimpleNamespace(status=[status]))
    assert a.diagnostics["values"]["transport_tx_frames"] == "123"
    assert not b.diagnostics


@pytest.mark.parametrize("count", [0, 1])
def test_incomplete_parameter_read_cannot_write_rates(count):
    calls = []

    def read(binding, client, request):
        calls.append(client)
        return SimpleNamespace(
            values=[SimpleNamespace(type=3, double_value=10)] * count
        )

    bridge = SimpleNamespace(_call_parameters=read)
    binding = SimpleNamespace(parameters=object(), declared_parameters=frozenset())
    with pytest.raises(RuntimeError, match="参数数量"):
        RosBridge._apply_polling(bridge, binding, True, True)
    assert calls == [binding.parameters]


def test_early_operation_result_is_replayed_once_after_acceptance():
    from linkerbot_hand_gui.ros_bridge import Binding
    from linkerbot_hand_gui.store import StateStore

    bridge = object.__new__(RosBridge)
    bridge.store = StateStore()
    binding = Binding("test", SimpleNamespace(client_id=123))
    device = bridge.store.add("/hand", binding.client)
    status = {"command_id": "42", "client_id": "0", "user_sequence": "0", "stage": 3}

    def submit(*_):
        bridge._operation_statuses(device.name, binding, [status])
        return SimpleNamespace(accepted=True, command_id=42)

    bridge._call_parameters = submit
    result = bridge._operate_device(device.name, binding, "enable")
    assert [(s["stage"], s["user_sequence"]) for s in device.statuses] == [
        (1, str(result.user_sequence)),
        (3, str(result.user_sequence)),
    ]
    assert list(binding.operation_cache) == [status]
    assert not binding.operation_ids
