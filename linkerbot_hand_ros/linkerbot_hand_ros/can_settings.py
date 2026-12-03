"""Device-side CAN configuration managed by the owning lifecycle node."""

import logging
from dataclasses import replace

from linkerbot_hand import (
    CommandStage,
    HandDevice,
    TransportKind,
    get_declared_capabilities,
)

from .transport_config import SocketCANConfiguration, VendorCANFDConfiguration
from .transport_factory import create_hand_device


def configure_can(device, configuration, channel, request, response, adopt):
    caps = device.get_capabilities()
    if not caps.operations.read_can_configuration:
        raise ValueError("该设备不支持读取 CAN 配置")
    wire = caps.transport.kind.value
    before = device.get_can_configuration()
    current = "can_fd" if before.interface_type == 2 else "can"
    socket = (
        configuration.transport
        if isinstance(configuration.transport, SocketCANConfiguration)
        else None
    )
    recipes = (
        {spec.kind.value: spec for spec in channel.transport_specs} if channel else {}
    )
    if channel and channel.provider == "socketcan":
        socket = SocketCANConfiguration(channel.name)
    vendor = isinstance(configuration.transport, VendorCANFDConfiguration)
    response.can_switch_mode = (
        socket is not None or vendor or {"can", "can_fd"} <= recipes.keys()
    ) and caps.model in ("O6", "O30")
    response.active_mode, response.mode, response.brs = wire, current, before.brs
    if request.action == "read":
        return
    serial = caps.identity.serial_number
    if not serial or request.serial_number != serial or not caps.identity.verified:
        raise ValueError("设备序列号不匹配，请刷新设备信息")
    if request.action not in ("mode", "brs", "save"):
        raise ValueError("未知 CAN 配置操作")
    mode = request.mode if request.action == "mode" else current
    brs = request.brs if request.action == "brs" else before.brs
    if mode not in ("can", "can_fd") or (mode == "can" and brs):
        raise ValueError("经典 CAN 要求先关闭 BRS")
    if request.action == "mode" and mode != current and not response.can_switch_mode:
        raise ValueError("当前适配器无法在目标模式验证设备")
    expected = replace(before, interface_type=2 if mode == "can_fd" else 1, brs=brs)

    def verify(hand, active):
        if hand.get_capabilities().identity.serial_number != serial:
            raise RuntimeError("重新连接后设备序列号不匹配")
        if hand.get_can_configuration() != expected:
            raise RuntimeError("设备回读与目标配置不符")
        response.active_mode, response.mode, response.brs = active, mode, brs

    def persist(hand):
        if request.save or request.action == "save":
            command = hand.save_parameters()
            if command.wait(1.0) != CommandStage.ACKNOWLEDGED:
                raise RuntimeError("Flash 保存未确认，请检查设备")
            response.saved = True

    if expected == before:
        verify(device, wire)
        persist(device)
        return
    alternate = None
    if mode != wire and request.action == "mode":
        kind = TransportKind(mode)
        config = replace(
            configuration.device_config,
            hop_transport=kind,
            hop_brs=brs,
            hop_request_id=before.request_id,
        )
        if mode in recipes:
            alternate = HandDevice(
                model=caps.model,
                side=caps.side.value,
                protocol="hop",
                config=config,
                transport=recipes[mode].create_transport(),
            )
        elif socket or vendor:
            alternate = create_hand_device(
                replace(
                    configuration,
                    declared_capabilities=get_declared_capabilities(
                        caps.model,
                        side=caps.side.value,
                        protocol="hop",
                        transport_kind=kind,
                    ),
                    transport=replace(
                        socket,
                        data_bitrate=None,
                        auto_reconfigure=False,
                        receive_own_messages=False,
                    )
                    if socket
                    else configuration.transport,
                    device_config=config,
                )
            )
    device.stop_polling()
    try:
        if request.action == "mode":
            device.set_can_mode(mode)
        else:
            device.set_can_brs(brs)
    except Exception:
        device.open()
        device.start_polling(configuration.polling_plan)
        raise
    if alternate is not None:
        adopted = False
        try:
            try:
                alternate.open()
            except Exception:
                logging.getLogger(__name__).warning(
                    "Could not open the device in %s mode; checking the original connection",
                    mode,
                    exc_info=True,
                )
            else:
                verify(alternate, mode)
                adopt(alternate, config)
                adopted = True
                persist(alternate)
                response.message = "设备已切换，驱动已恢复轮询"
                return
        finally:
            if not adopted:
                alternate.close()
    device.open()
    try:
        verify(device, wire)
        persist(device)
        if wire != mode:
            response.message = (
                "寄存器已更新，当前帧格式尚未改变，请在设备重启后重新发现"
            )
    finally:
        device.start_polling(configuration.polling_plan)
