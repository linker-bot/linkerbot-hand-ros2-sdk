"""Polling rate snapshots and teardown do not resurrect stale configurations."""

import threading
from types import SimpleNamespace

import pytest
from linkerbot_hand_gui.polling import RATE_STREAMS, check_channels, query_disabled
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
    from dataclasses import replace

    from diagnostic_msgs.msg import DiagnosticArray
    from linkerbot_hand import HealthStatus, TransportMetrics
    from linkerbot_hand_gui.store import StateStore
    from linkerbot_hand_ros.diagnostics import build_diagnostic_status

    store = StateStore()
    a = store.add("/left/hand", None)
    b = store.add("/right/hand", None)
    bridge = SimpleNamespace(store=store, bindings={a.name: None, b.name: None})
    # Use the driver's default payload, not a hand-crafted verbose message.
    counters = TransportMetrics(tx_frames=123, rx_frames=97, tx_bytes=984, rx_bytes=582)
    status = build_diagnostic_status(
        node_name=a.name,
        model="L6",
        active=True,
        health=replace(HealthStatus.initial(), transport=counters),
    )
    RosBridge._diagnostics(bridge, DiagnosticArray(status=[status]))
    values = store.snapshot("observer")[0]["diagnostics"]["values"]
    assert values["transport_tx_frames"] == "123"
    assert values["transport_rx_frames"] == "97"
    assert values["transport_tx_bytes"] == "984"
    assert values["transport_rx_bytes"] == "582"
    assert values["transport_bus_errors"] == "none"
    assert not b.diagnostics


def test_angle_rates_follow_real_diagnostics_not_browser_updates():
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from linkerbot_hand_gui.store import StateStore

    now = 1.0
    store = StateStore(clock=lambda: now)
    device = store.add("/left", None)
    bridge = SimpleNamespace(store=store, bindings={device.name: None})

    def observe(sent, feedback, reads, **extra):
        values = {
            "connected": "True",
            "connection_generation": "1",
            "command_angle_target_dispatched": str(sent),
            "channel_angles_command_feedback_samples": str(feedback),
            "channel_angles_completed_reads": str(reads),
            **extra,
        }
        status = DiagnosticStatus(
            name="/left: hand_driver",
            values=[KeyValue(key=k, value=v) for k, v in values.items()],
        )
        RosBridge._diagnostics(bridge, DiagnosticArray(status=[status]))
        return device.diagnostics["angle_rates"]

    assert observe(10, 8, 5) == {}
    now += 0.5
    rates = observe(130, 127, 12)
    assert rates == {"dispatch_hz": 240, "feedback_hz": 238, "read_hz": 14}
    now += 0.1
    assert store.snapshot("observer")[0]["diagnostics"]["angle_rates"] == rates
    now += 0.9
    # A counter reset is unknown, a real zero delta is valid.
    assert observe(130, 0, 13) == {"dispatch_hz": 0, "read_hz": 1}
    now += 1
    assert observe(131, 2, 14, connection_generation="2") == {}
    now += 1
    assert observe(132, 3, 15, connection_generation="2", connected="False") == {}
    now += 1
    assert observe(133, 4, 16, connection_generation="2") == {}
    now += 4
    assert observe(134, 5, 17, connection_generation="2") == {}
    store.invalidate(device)
    now += 1
    assert observe(135, 6, 18, connection_generation="2") == {}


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


def _driver(rates):
    """Record the actual ROS parameter requests without starting a ROS node."""
    from linkerbot_hand_gui.ros_bridge import Binding

    binding = Binding("test", None)
    binding.parameters, binding.setter = object(), object()
    binding.declared_parameters = frozenset((*rates, "command_rate_hz"))
    writes = []

    def call(_binding, client, request):
        if client is binding.parameters:
            assert set(request.names) == set(rates)
            return SimpleNamespace(
                values=[
                    SimpleNamespace(type=3, double_value=rates[k])
                    for k in request.names
                ]
            )
        assert client is binding.setter
        patch = {p.name: p.value.double_value for p in request.parameters}
        writes.append(patch)
        rates.update(patch)
        return SimpleNamespace(result=SimpleNamespace(successful=True))

    bridge = SimpleNamespace(_call_parameters=call)

    def apply(angles=None, force=None, **settings):
        return RosBridge._apply_polling(bridge, binding, angles, force, **settings)

    return apply, writes


def test_poll_rate_names_match_driver_when_installed():
    config = pytest.importorskip("linkerbot_hand_ros.driver_config")
    assert RATE_STREAMS.keys() == config.POLL_RATE_PARAMETERS.keys()


def test_individual_rates_use_one_atomic_patch_and_preserve_other_driver_edits():
    current = dict.fromkeys(RATE_STREAMS, 0.0)
    current.update(angles_hz=20.0, force_xyz_hz=12.0, temperature_hz=3.0)
    apply, writes = _driver(current)
    result = apply(rates={"current_hz": 4.5, "faults_hz": 8})
    assert writes == [{"current_hz": 4.5, "faults_hz": 8.0}]
    assert result["temperature_hz"] == 3 and result["force_xyz_hz"] == 12
    current["current_hz"] = 7.0
    apply(False, False)
    assert current["current_hz"] == 7 and current["force_xyz_hz"] == 0
    apply(True, True)
    assert current["force_xyz_hz"] == 12 and current["force_hz"] == 0
    assert current["angles_hz"] == 20
    assert all("current_hz" not in patch for patch in writes[1:])


def test_rate_patch_validates_live_conflicts_and_legacy_declarations_before_write():
    apply, writes = _driver({"angles_hz": 20.0, "force_hz": 10.0, "force_fn_hz": 0.0})
    with pytest.raises(ValueError, match="不能同时"):
        apply(rates={"force_fn_hz": 8})
    for key in ("command_rate_hz", "force_xyz_hz", "voltage_limits_hz"):
        with pytest.raises(ValueError, match="未提供"):
            apply(rates={key: 4})
    assert not writes
    apply(rates={"force_hz": 0, "force_fn_hz": 8})
    assert writes == [{"force_hz": 0, "force_fn_hz": 8}]


def test_shortcuts_for_absent_parameter_groups_are_disabled():
    apply, _ = _driver({"current_hz": 2.0})
    result = apply(rates={"current_hz": 4})
    assert result["angles_resume_hz"] == result["force_resume_hz"] == 0


@pytest.mark.parametrize(
    "model,protocol,independent",
    [
        ("L20", "legacy", False),
        ("L20", "modbus_rtu", True),
        ("L20Lite", "legacy", True),
        ("O30", "hop", False),
    ],
)
def test_fn_and_fns_can_share_a_physical_query(model, protocol, independent):
    description = {"model": model, "protocol": protocol}
    rates = {"force_hz": 0, "force_fn_hz": 10, "force_fns_hz": 0}
    assert not query_disabled("force_fn", rates, description)
    assert query_disabled("force_fns", rates, description) is independent
    rates.update(force_fn_hz=0, force_fns_hz=10)
    assert query_disabled("force_fn", rates, description) is independent
    # Older drivers only declared an aggregate force parameter.
    assert query_disabled("force_fn", {"force_hz": 0}, description)


def test_polling_store_uses_actual_topics_and_marks_only_disabled_streams_stale():
    from linkerbot_hand_gui.store import RequestError, StateStore

    calls = []

    def submit(angles, force, *, rates):
        assert angles is force is None
        calls.append(rates)
        return rates

    store = StateStore()
    session = store.open_session()
    device = store.add("/test", SimpleNamespace(set_polling=submit))
    device.connection = {
        "polling_configurable": True,
        "current_hz": 10,
        "speeds_hz": 15,
        "torques_hz": 0,
    }
    device.interfaces = {"topics": ["currents", "measured_speeds"]}
    for name in device.interfaces["topics"]:
        store.update(device.name, name, {"meta": {"sequence": 1}})

    def change(seq, patch):
        store.operate(
            session,
            {
                "request_id": seq,
                "device": device.name,
                "epoch": device.epoch,
                "action": "polling",
                "rates": patch,
            },
        )

    invalid = [{}, {"torques_hz": 1}, {"angles_hz": 1}, {"current_hz": True}]
    for seq, patch in enumerate(invalid, start=1):
        with pytest.raises(RequestError):
            change(seq, patch)
    change(5, {"current_hz": 0})
    assert calls == [{"current_hz": 0}]
    state = store.snapshot(session)[0]["streams"]
    assert state["currents"]["stale"] and state["currents"]["query_disabled"]
    assert not state["measured_speeds"]["stale"]
    change(6, {"current_hz": 5})
    state = store.snapshot(session)[0]["streams"]
    assert state["currents"]["stale"] and not state["currents"]["query_disabled"]
    store.update(device.name, "currents", {"meta": {"sequence": 2}})
    assert not store.snapshot(session)[0]["streams"]["currents"]["stale"]
    store.invalidate(device)
    assert not device.samples_before_polling


def test_polling_permits_sensor_discovery_and_diagnostic_faults_without_topics():
    check_channels({"force_hz": 8}, [], {"tactile_state": "undiscovered"}, None)
    sensors = [{"fields": [{"semantic": "xyz"}]}]
    check_channels({"force_xyz_hz": 8}, [], {"sensors": sensors}, None)
    with pytest.raises(ValueError, match="未提供"):
        check_channels({"force_fns_hz": 8}, [], {"sensors": sensors}, None)
    description = {"streams": [{"semantic": "faults"}]}
    check_channels({"faults_hz": 5}, [], description, None)
    description.update(model="O30", protocol="hop", connection_generation="2")
    info = SimpleNamespace(
        identity_generation="1", payload={"protocol_version": "0.0.4"}
    )
    for sample in (None, info):
        with pytest.raises(ValueError, match="0.0.4"):
            check_channels({"faults_hz": 5}, ["faults"], description, sample)
    info.identity_generation = "2"
    check_channels({"faults_hz": 5}, ["faults"], description, info)
    info.payload["protocol_version"] = "0.0.3"
    with pytest.raises(ValueError, match="0.0.4"):
        check_channels({"faults_hz": 5}, ["faults"], description, info)
    check_channels({"faults_hz": 0}, [], description, info)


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
