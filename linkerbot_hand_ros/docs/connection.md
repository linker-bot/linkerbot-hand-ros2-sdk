# Prepare the communication interface

Complete [installation](quick_start.md) first. Use one hand per physical CAN/CAN FD
channel; use a separate channel for each hand in a multi-hand deployment.
The ROS installation guide targets Ubuntu 22.04/Humble or Ubuntu 24.04/Jazzy. Windows adapter configuration follows
SDK capabilities, but Windows ROS and hardware operation require platform validation.

## SocketCAN on Linux

Install the adapter's driver/firmware until Linux exposes a network interface such as `can0`.
A serial port alone does not provide a SocketCAN FD interface. Configure the link before
starting a driver; discovery does not bring links up or alter their bitrates.

The standard classic CAN interface uses 1 Mbit/s:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

For L30 or a HOP hand already configured for CAN FD, the standard interface uses
1 Mbit/s arbitration and 5 Mbit/s data:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up
ip -details -statistics link show can0
```

L30 requires the declared data bitrate. Match HOP mode and BRS to the device's existing
configuration. When BRS is off and the SDK does not constrain the data
bitrate, ROS adopts the existing link's value, falling back to 5 Mbit/s when it cannot
inspect the link. The FD interface still needs the correct arbitration rate.

## Vendor adapters

MiniCANFD requires the vendor driver and `libcanbus.so` (Linux) or `HCanbus.dll` (Windows). PCAN requires PCANBasic and its driver; SLCAN FD requires verified CANable 2.0 FD firmware. Match library architecture to the Python process.

The MiniCANFD library is needed only when using that backend. `LINKERBOT_CANFD_LIB`
is an optional override for a custom library location; a system-installed library
needs no environment variable. SocketCAN, PCAN and SLCAN do not use it.

Linux adapters exposed as `can0` use SocketCAN. SDK adapter support on Windows does not establish a validated Windows ROS deployment.

## Choose a connection method

- [Manual connection](manual_connection.md): supply a known model and interface.
- [Automatic connection](discovery.md): identify one hand or discover multiple hands and save a deployment.

Before rescanning or using an SDK script on the same device, stop the old driver and perform deactivate and cleanup.

[Back to overview](getting_started.md) · [简体中文](zh/connection.md)
