"""Exercise the Web angle path against real SDK joint layouts, without hardware."""

from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from linkerbot_hand.capabilities.registry import get_declared_capabilities
from linkerbot_hand_gui.ros_bridge import _web_description
from linkerbot_hand_gui.store import RequestError, StateStore
from linkerbot_hand_ros.conversion import device_description_to_message


def controls(model, protocol=None, *, side="right"):
    caps = get_declared_capabilities(
        model, side=None if model == "L30" else side, protocol=protocol
    )
    message = device_description_to_message(caps, connection_generation=1)
    message.verified = True
    description = _web_description(message)
    store = StateStore(clock=lambda: 1.0)
    client = Mock()
    client.is_ready.return_value = True
    client.set_angles.return_value = SimpleNamespace(client_id=1, user_sequence=1)
    client.force_set_angles.return_value = SimpleNamespace(client_id=1, user_sequence=2)
    device = store.add("/hand", client)
    store.description(device.name, description)
    store.update(
        device.name,
        "angles",
        {
            "raw": [0] * len(message.joints),
            "meta": {"sequence": "1", "connection_generation": "1"},
        },
    )
    session = store.open_session()

    def send(request_id, **fields):
        return store.operate(
            session,
            {
                "device": device.name,
                "generation": device.generation,
                "epoch": device.epoch,
                "request_id": request_id,
                "action": "angle",
                **fields,
            },
        )

    return device, client, send


@pytest.mark.parametrize(
    "model, joint, opened, closed",
    [
        ("L6", "thumb_abd", 255, 160),
        ("O6", "thumb_abd", 255, 195),
        ("L20Lite", "index_abd", 254, 201),
        ("L20", "thumb_rotation", 255, 255),
        ("L20", "thumb_tip", 255, 110),
        ("L30", "pinky_abd", -58, -8),
    ],
)
def test_whole_hand_uses_model_specific_raw_targets(model, joint, opened, closed):
    device, client, send = controls(model)
    assert not device.description["pose_unavailable"]
    names = [j["name"] for j in device.description["joints"]]
    send(1, pose="open")
    send(2, pose="fist")
    assert client.set_angles.call_count == 2
    for sent, expected in zip(
        client.set_angles.call_args_list, (opened, closed), strict=True
    ):
        raw = dict(zip(names, sent.args[0], strict=True))
        assert raw[joint] == expected
    client.force_set_angles.assert_not_called()


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("action", ["angle", "force_angle"])
def test_o30_poses_follow_channel_order_and_become_the_edit_baseline(side, action):
    device, client, send = controls("O30", side=side)
    device.interfaces = {"services": ["force_set_angles"]}
    opened = [54, 6, 147, 126, 112, 89, 160] + [0] * 13
    fist = [97, 76, 78, 90, 77, 34, 146, 232, 222, 220]  # 01–10
    fist += [222, 231, 229, 219, 221, 114, 230, 225, 219, 219]  # 11–20
    send(1, pose="open", action=action)
    send(2, pose="fist", action=action)
    expected = [call(opened), call(fist)]
    assert client.set_angles.call_args_list == (expected if action == "angle" else [])
    assert client.force_set_angles.call_args_list == (
        expected if action == "force_angle" else []
    )
    send(3, index=0, value=20)
    client.set_angles.assert_called_with([20, *fist[1:]])


def test_invalid_pose_never_reaches_the_driver():
    device, client, send = controls("L6")
    with pytest.raises(RequestError, match="未知"):
        send(1, pose="other")
    with pytest.raises(RequestError, match="同时"):
        send(2, pose="open", index=0, value=10)
    device.paused = True
    with pytest.raises(RequestError, match="暂停"):
        send(3, pose="open")
    device.paused = False
    joints = device.description["joints"]
    joints[0]["raw_angle_range"]["maximum"] = 200
    with pytest.raises(RequestError, match="设备范围"):
        send(4, pose="open")
    joints[0]["name"] = joints[1]["name"]
    with pytest.raises(RequestError, match="不匹配"):
        send(5, pose="fist")
    client.set_angles.assert_not_called()


def test_l20_can_and_modbus_send_identical_raw_poses():
    can, _, send_can = controls("L20")
    modbus, _, send_modbus = controls("L20", "modbus_rtu")
    assert not modbus.description["pose_unavailable"]
    for request_id, pose in enumerate(("open", "fist"), 1):
        send_can(request_id, pose=pose)
        send_modbus(request_id, pose=pose)
        assert modbus.target == can.target
        assert modbus.target[:2] == [255, 128]


def test_l30_z_rejects_jingyi_poses_and_uses_its_own_thumb_limits():
    from linkerbot_hand import ProtocolKind

    if not hasattr(ProtocolKind, "L30_Z"):
        pytest.skip("L30-Z SDK required")
    device, client, send = controls("L30", "l30_z")
    assert device.description["pose_unavailable"] == "缺少 L30-Z 预设"
    for request_id, pose in enumerate(("open", "fist"), 1):
        with pytest.raises(RequestError, match="缺少 L30-Z 预设"):
            send(request_id, pose=pose)
    client.set_angles.assert_not_called()
    send(3, index=1, value=1500)
    client.set_angles.assert_called_once_with([0, 1500] + [0] * 15)
    with pytest.raises(RequestError, match="设备声明范围"):
        send(4, index=1, value=1501)
    assert client.set_angles.call_count == 1


@pytest.mark.parametrize("side", ["left", "right"])
def test_o6b_uses_dashboard_gestures_without_changing_product(side):
    from linkerbot_hand import SUPPORTED_MODELS

    if "O6B" not in SUPPORTED_MODELS:
        pytest.skip("O6B SDK required")
    device, client, send = controls("O6B", side=side)
    assert device.description["model"] == "O6B"
    assert device.description["protocol"] == "hop"
    assert not device.description["pose_unavailable"]
    send(1, pose="open")
    send(2, pose="fist")
    assert client.set_angles.call_args_list == [
        call([255] * 6),
        call([75, 195, 26, 28, 25, 25]),
    ]
    device.description["joints"][0]["name"] = "unknown"
    with pytest.raises(RequestError, match="不匹配"):
        send(3, pose="open")
    assert client.set_angles.call_count == 2


def test_a30_has_no_pose_but_still_allows_slider_edits():
    from linkerbot_hand import SUPPORTED_MODELS

    if "A30" not in SUPPORTED_MODELS:
        pytest.skip("A30 SDK required")
    device, client, send = controls("A30")
    assert device.description["pose_unavailable"] == "缺少 A30 预设"
    with pytest.raises(RequestError, match="缺少 A30 预设"):
        send(1, pose="fist")
    send(2, index=1, value=44)
    client.set_angles.assert_called_once_with([0, 44] + [0] * 19)
