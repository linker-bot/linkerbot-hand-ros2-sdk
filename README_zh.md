# Linkerbot Hand ROS 2

[English](README.md) | 简体中文

本仓库包含三个可由 ROS 2 独立发现的 package：

- [`linkerbot_hand_msgs`](./linkerbot_hand_msgs)：类型化消息和服务。
- [`linkerbot_hand_ros`](./linkerbot_hand_ros)：Lifecycle 驱动和配套工具。
- [`linkerbot_hand_gui`](./linkerbot_hand_gui)：多型号 ROS 灵巧手 Web 上位机。

## 快速启动

Ubuntu 22.04 使用 ROS 2 Humble，Ubuntu 24.04 使用 Jazzy。使用对应的系统 Python，各发行版使用独立工作空间。
构建前[从 PyPI 或本地 wheel](linkerbot_hand_ros/docs/zh/quick_start.md#原生-sdk-安装包) 安装 `linkerbot-hand==2.1.1` 和 `linkerbot-transport[all]==2.1.1`。
两个 SDK 必须一起升级。新版 Transport 与旧版 Hand 不兼容，请勿单独替换 Transport。

1. 按[快速入门](linkerbot_hand_ros/docs/zh/quick_start.md)安装并构建。
2. [准备通信接口](linkerbot_hand_ros/docs/zh/connection.md)，启动唯一一只手：

   ```bash
   ros2 launch linkerbot_hand_ros hand.launch.py discover:=true
   ```

3. 在另一个已加载环境的终端读取首组角度：

   ```bash
   ros2 topic echo --once --qos-reliability best_effort /linkerbot_hand/state/angles
   ```

[完整使用手册](linkerbot_hand_ros/README_zh.md) ·
[型号功能](linkerbot_hand_ros/docs/zh/models.md) ·
[ROS API](linkerbot_hand_ros/docs/zh/ros_api.md) ·
[更新 SDK 与 ROS](linkerbot_hand_ros/docs/zh/update.md)

运行 `ros2 launch linkerbot_hand_gui hand_gui.launch.py` 打开[Web 上位机](linkerbot_hand_ros/docs/zh/gui.md)。

驱动、Web 和业务节点使用同一套消息定义。Humble 和 Jazzy 均从 `~/state/force_<字段>` 获取触觉，布局由设备描述提供。可选的 `~/joint_states.position` 是 SDK 原始值，不能直接当作机械臂的弧度。臂手实机联合采集时保持 Hand 的 `use_sim_time=false`，并在新版 Arm ROS 2 配置 `feedback_stamp_clock: system`。

单手发现时，如果唯一的 HOP 候选只缺侧别，请显式指定 `side:=right` 或 `side:=left`。[A30](linkerbot_hand_ros/docs/zh/a30.md) 手动连接时省略侧别仍默认左手，诊断标为未核实。请求 ID 不能证明左右手。

驱动与 Web 请配套更新。在 ROS 中关闭角度回写后，旧页面的续租不会重新启动回写。关闭角度轮询后，控制权转移后的首次单轴编辑需要重新读取整手位置，详见 [Web 控制](linkerbot_hand_ros/docs/zh/gui.md)。

项目专属的验证命令见[开发检查](DEVELOPMENT.md)。

## 贡献与许可证

欢迎用中文或英文参与贡献，请遵循[Linkerbot 贡献指南](https://github.com/linker-bot/.github/blob/main/CONTRIBUTING.md)。
安全问题请按[组织安全策略](https://github.com/linker-bot/.github/blob/main/SECURITY.md)私下报告。

本项目采用 [MIT 许可证](LICENSE)。
