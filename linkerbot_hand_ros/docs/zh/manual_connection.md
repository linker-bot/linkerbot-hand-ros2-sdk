# 手动连接

先[准备通信接口](connection.md)，每个终端[加载 ROS 环境](quick_start.md#4-每个终端加载环境)。每只手使用独立物理通道。

## SocketCAN

填写实际型号、左右手和接口：

```bash
ros2 launch linkerbot_hand_ros hand.launch.py \
  model:=o6 side:=right \
  transport_json:='{"backend":"socketcan","channel":"can0"}'
```

`socketcan` 根据型号能力选择经典 CAN 或 FD。
`model` 不区分大小写：`l6`、`o6`、`l20lite`（也接受 `l20-lite`）、`l20`、`o20`、`l30`、`o30`。
`side` 使用 `left/right`；L30 的配置侧别必须为空：

```bash
ros2 launch linkerbot_hand_ros hand.launch.py \
  model:=l30 side:='' \
  transport_json:='{"backend":"socketcan","channel":"can0"}'
```

## O6/O30 HOP 经典 CAN 与 CAN FD

明确指定协议和设备**当前**使用的帧格式：

```bash
ros2 launch linkerbot_hand_ros hand.launch.py \
  model:=o6 side:=right protocol:=hop hop_transport:=can \
  hop_request_id:=1 hop_brs:=false \
  transport_json:='{"backend":"socketcan","channel":"can0"}'
```

CAN FD 使用 `hop_transport:=can_fd`，O30 使用相同参数。
`protocol` 留空时沿用 SDK 默认协议（O6：Legacy，O30：HOP）；
请求 ID 为 `-1` 时沿用 SDK 默认值（O6：1；O30：右手 1、左手 2）。
这些静态参数只选择主机端控制方式，不切换设备模式，也不配置主机接口；
启动前须配置匹配的波特率。

驱动运行时，可通过 Web 的「设备信息 → CAN 通信配置」选择模式与 BRS。
修改先显示为「待保存」，点击「保存当前配置到 Flash」才会应用修改并请求设备写入 Flash。
重新读取设备配置会放弃页面上的待保存修改。

`discover:=true` 时不要指定手动协议和端点参数，协议、帧格式、请求 ID 与 BRS
由 SDK 发现配方提供；探测 ID、BRS 应放在发现配置中。

## MiniCANFD

HOP O6、O30 的 MiniCANFD 连接支持经典 CAN 和 CAN FD。使用 Web 的「设备信息 → CAN 通信配置」可读取设备模式和 BRS 状态、切换模式并选择保存到 Flash。切换为经典 CAN 前请先关闭 BRS。ROS 客户端可调用驱动的私有服务 `~/can_configuration`（`linkerbot_hand_msgs/srv/ConfigureCAN`），`action` 可取 `read`、`brs`、`mode` 或 `save`。写操作需传当前设备的 `serial_number`，`mode` 可取 `can` 或 `can_fd`。响应中 `active_mode` 表示当前通信帧格式，`mode` 表示设备寄存器配置，`saved` 表示本次保存已获设备确认。

安装厂商驱动及与进程位数匹配的动态库：Linux 为 `libcanbus.so`，Windows 为 `HCanbus.dll`。
`linkerbot-transport` 默认从系统查找厂商库。若安装在自定义位置，可将 `LINKERBOT_CANFD_LIB` 设为动态库文件的完整路径。

O6（`protocol:=hop`）、O20、L30、O30 可使用手工 `vendor_canfd` 后端：

```bash
ros2 launch linkerbot_hand_ros hand.launch.py \
  model:=o30 side:=right \
  transport_json:='{"backend":"vendor_canfd","device_index":0,"channel_index":0,"library_path":"/opt/minicanfd/libcanbus.so"}'
```

Linux 的两个编号分别是设备和通道；Windows 的 `device_index` 是 DLL 的 `devNum`，
`channel_index` 固定为 0。手工连接只使用指定编号，可选 JSON 字段见[参数配置](configuration.md#transport-json)。

自动枚举时，将以下内容保存为设置文件，并在 `discover:=true` 后传入
`discovery_config:=/绝对路径/settings.yaml`：

```yaml
backends: [minicanfd]
minicanfd:
  library_path: /opt/minicanfd/libcanbus.so
```

未指定通道时，Linux 对每个适配器先检查通道 0；没有身份候选且已成功清理连接时再检查 1。
通道 0 不是 FD 时直接检查 1；在 0 找到候选后不再回退。
显式全局 `channels` 或 `minicanfd.linux_channels` 会关闭自动回退。Windows 枚举可用 FD 通道。
随包模板是固定通道示例；需要自动枚举时省略模板中的通道筛选。

## PCAN 与 SLCAN

Linux 下驱动提供 `can0` 后使用 SocketCAN。
Windows 经典 PCAN 可通过手工 `python_can` JSON 指定
`interface_name="PCAN_USBBUS1"`、`interface_type="pcan"`。
PCAN FD 和 SLCAN FD 使用[发现设置](discovery_examples.md)，手工 `python_can` 仅支持经典 CAN。

PCAN 需要 PCANBasic 和厂商驱动。SLCAN FD 需要 CANable 2.0 FD 固件；默认枚举 USB
`16D0:117E`，串口速率 115200。其他设备显式填写通道。`tty_baudrate` 是串口速率，与 CAN 速率分开设置。


连接后按[快速开始](quick_start.md#5-连接一只手)检查 active、身份和角度，再使用[对应型号的功能](getting_started.md#设备功能)。多手手动配置见[参数配置](configuration.md#多设备)。

[返回总览](getting_started.md) · [English](../manual_connection.md)
