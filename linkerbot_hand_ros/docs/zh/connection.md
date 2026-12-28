# 准备通信接口

先完成[安装](quick_start.md)。一条物理 CAN/CAN FD 通道连接一只手，多手分别使用独立通道。
本仓库安装流程面向 Ubuntu 22.04/Humble 或 Ubuntu 24.04/Jazzy；Windows 适配器配置沿用 SDK 能力，Windows ROS 与硬件运行需单独验证。

## Linux SocketCAN

安装适配器驱动或固件，确认系统提供 `can0` 等网络接口。仅出现串口名不代表具备 SocketCAN FD。
启动驱动前配置接口；自动发现不会修改接口状态或速率。

标准经典 CAN 接口使用 1 Mbit/s：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

对于 L30 或设备已设为 CAN FD 的 HOP 灵巧手，标准接口配置为仲裁 1 Mbit/s、数据 5 Mbit/s：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up
ip -details -statistics link show can0
```

L30 要求使用能力声明的数据速率。HOP 灵巧手的模式和 BRS 须与设备当前配置匹配。
BRS 关闭且 SDK 未约束数据段速率时，ROS 采用当前链路值，读取不到时回落到 5 Mbit/s。
FD 接口仍须使用正确的仲裁速率。

## 厂商适配器

MiniCANFD 需安装厂商驱动及 `libcanbus.so`（Linux）或 `HCanbus.dll`（Windows）。PCAN 需安装 PCANBasic 和驱动；SLCAN FD 需确认 CANable 2.0 FD 固件。动态库位数须与 Python 进程一致。

仅使用 MiniCANFD 时才需要其厂商库。`LINKERBOT_CANFD_LIB` 是自定义库路径的可选覆盖项，
系统已安装且能找到库时无需设置。SocketCAN、PCAN、SLCAN 不依赖该变量或 MiniCANFD 库。

Linux 通过 `can0` 等接口使用的适配器走 SocketCAN；Windows 的 SDK 适配器支持不代表 ROS Windows 部署已经验证。

## 选择连接方式

- [手动连接](manual_connection.md)：填写已知型号和接口。
- [自动连接](discovery.md)：识别一只手，或发现多只手并生成部署文件。

再次扫描或用 SDK 脚本访问同一设备前，先停止旧驱动并执行 deactivate、cleanup。

[返回总览](getting_started.md) · [English](../connection.md)
