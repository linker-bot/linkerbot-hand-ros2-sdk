"""Device faults use standard diagnostics; raw codes stay in SDK decoding."""

from types import SimpleNamespace

import pytest
from diagnostic_msgs.msg import DiagnosticStatus
from linkerbot_hand.api import _readings as native
from linkerbot_hand.api._projections import project_sample
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_ros.diagnostics import build_fault_diagnostics
from sample_data import native_meta


@pytest.mark.parametrize(
    "model,status_type",
    [
        ("L6", native.L6FaultStatus),
        ("L20", native.L20FaultStatus),
        ("L20Lite", native.L20LiteFaultStatus),
        ("O6", native.O6FaultStatus),
        ("O30", native.JointFaultStatus),
        ("L30", native.L30FaultStatus),
    ],
)
@pytest.mark.parametrize("raw", [0, *(1 << bit for bit in range(8)), 255])
@pytest.mark.parametrize("verbose", [False, True])
def test_decoded_faults_remain_visible_without_raw_or_boolean_duplicates(
    model, status_type, raw, verbose
):
    caps = get_declared_capabilities(
        model, **({} if model == "L30" else {"side": "right"})
    )
    status = status_type(raw)
    sample = project_sample(
        native.FaultSample(
            (raw,) * len(caps.joints),
            native_meta(),
            statuses=(status,) * len(caps.joints),
        ),
        caps,
    )
    snapshot = SimpleNamespace(fault_statuses=sample, connection_generation=1)
    age = SimpleNamespace(valid=True, stale=False, sequence=1, connection_generation=1)
    health = SimpleNamespace(
        channels=(SimpleNamespace(channel="faults", data_age=age),)
    )
    result = build_fault_diagnostics(
        node_name="/hand",
        model=model,
        snapshot=snapshot,
        capabilities=caps,
        health=health,
        verbose=verbose,
    )[0]
    assert result.name == "/hand: faults"
    assert result.level == (DiagnosticStatus.ERROR if raw else DiagnosticStatus.OK)
    values = {value.key: value.value for value in result.values}
    assert ("sequence" in values) == verbose
    assert values["collected_at.sec"] == str(sample.meta.collected_at.sec)
    assert values["collected_at.nanosec"] == str(sample.meta.collected_at.nanosec)
    for code in sample.fault_statuses[0]:
        assert code in values[caps.joint_names[0]]
    assert not hasattr(sample, "raw")
    age.stale = True
    assert (
        build_fault_diagnostics(
            node_name="/hand",
            model=model,
            snapshot=snapshot,
            capabilities=caps,
            health=health,
            verbose=verbose,
        )[0].level
        == DiagnosticStatus.STALE
    )
