# Linkerbot Hand ROS 2

English | [简体中文](README_zh.md)

This repository contains three independently discoverable ROS 2 packages:

- [`linkerbot_hand_msgs`](./linkerbot_hand_msgs): typed messages and services.
- [`linkerbot_hand_ros`](./linkerbot_hand_ros): the Lifecycle driver and tools.
- [`linkerbot_hand_gui`](./linkerbot_hand_gui): browser console for ROS hand drivers.

## Quick Start

Use ROS 2 Humble on Ubuntu 22.04 or Jazzy on Ubuntu 24.04. Use the matching
system Python and a separate workspace for each ROS distribution.
Clone only this repository. Installing `linkerbot-hand` with pip also installs
Transport and the CAN, CAN FD and RS485 Python dependencies.

1. [Install and build](linkerbot_hand_ros/docs/quick_start.md).
2. [Prepare the adapter](linkerbot_hand_ros/docs/connection.md), then launch one hand:

   ```bash
   ros2 launch linkerbot_hand_ros hand.launch.py discover:=true
   ```

3. In another configured terminal, read the first angle sample:

   ```bash
   ros2 topic echo --once --qos-reliability best_effort /linkerbot_hand/state/angles
   ```

[User manual](linkerbot_hand_ros/README.md) ·
[Model guide](linkerbot_hand_ros/docs/models.md) ·
[ROS API](linkerbot_hand_ros/docs/ros_api.md) ·
[Update the SDK and ROS](linkerbot_hand_ros/docs/update.md)

Open the [Web console](linkerbot_hand_ros/docs/gui.md) with `ros2 launch linkerbot_hand_gui hand_gui.launch.py`.

A30 preview support requires the companion SDK; see the [A30 guide](linkerbot_hand_ros/docs/a30.md).

Project-specific validation commands are documented in [Development checks](DEVELOPMENT.md).

## Contributing and license

English and Chinese contributions are welcome. Follow the
[Linkerbot contribution guide](https://github.com/linker-bot/.github/blob/main/CONTRIBUTING.md).
Report vulnerabilities privately using the
[organization security policy](https://github.com/linker-bot/.github/blob/main/SECURITY.md).

Licensed under the [MIT License](LICENSE).
