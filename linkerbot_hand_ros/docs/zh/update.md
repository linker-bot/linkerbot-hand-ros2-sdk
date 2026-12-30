# 更新 SDK 与 ROS

## Hand 与 Transport 2.1.1 配套更新

- 两个 SDK 必须一起安装。2.1.0 与 2.1.1 的原生绑定不兼容，请勿单独升级或回退 Transport。
- 从启动参数和配置文件移除 `o30_tactile_batch_reads`。SDK 按已接入的手指逐个选指，自动分页面读取触觉。
- O30 可通过已有服务查询和设置关节受力停止阈值。`command_rate_hz` 默认值为 0，表示自动选择下发上限：O30 CAN FD 为 2000 Hz，其余为 250 Hz。需要保留原上限时请显式填写正值。此设置不改变轮询频率。
- Web 收发测试固定发送启动时记录的实测姿态，逐条等确认。诊断分开显示命令下发、命令反馈与主动查询。命令行测频中，已接受命令的覆盖率超过 1% 即判定失败。

## 更新工作空间

更新前停止业务目标，deactivate/cleanup 驱动并退出进程。
保留本地修改；切换分支或快进失败时先处理分支状态，不用重置工作区绕过错误。

先按[安装指南](quick_start.md#1-选择-ros-发行版并准备环境)选择与系统匹配的 ROS 发行版。
下面按发行版区分 venv 和工作空间；已有同发行版安装使用其他路径时，替换为实际路径。
跨发行版安装使用独立工作空间，不能复用另一发行版的 build/install 产物。

在新终端加载构建环境：
先设置 `export LINKERBOT_ROS_DISTRO=humble` 或 `export LINKERBOT_ROS_DISTRO=jazzy`。

```bash
source "/opt/ros/${LINKERBOT_ROS_DISTRO}/setup.bash"
source "$HOME/venvs/linkerbot-hand-${ROS_DISTRO}/bin/activate"
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')${PYTHONPATH:+:$PYTHONPATH}"
```

从 PyPI 更新到配套的 2.1.1，然后快进 ROS 2 仓库。若使用[本地 wheel](quick_start.md#原生-sdk-安装包)，
请设置两个文件路径，并将第一条命令替换为 `python -m pip install --force-reinstall "$TRANSPORT_WHEEL" "$HAND_WHEEL"`。

```bash
python -m pip install --upgrade 'linkerbot-transport[all]==2.1.1' 'linkerbot-hand==2.1.1'
python -m pip check
git -C "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros" switch main
git -C "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros" pull --ff-only origin main
```

重建工作空间及依赖消息定义的下游包：

```bash
cd "$HOME/linkerbot_${ROS_DISTRO}_ws"
rosdep install --from-paths src --ignore-src -y --rosdistro "${ROS_DISTRO}"
rosdep check --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}"
python -m colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE="$(command -v python)"
source "$HOME/linkerbot_${ROS_DISTRO}_ws/install/setup.bash"
python -c 'import linkerbot_transport, linkerbot_hand; print("Python dependencies: OK")'
ros2 pkg prefix linkerbot_hand_msgs
ros2 pkg prefix linkerbot_hand_ros
ros2 pkg prefix linkerbot_hand_gui
ros2 pkg executables linkerbot_hand_gui
ros2 interface show linkerbot_hand_msgs/msg/HandJointCommand
```

确认依赖检查成功，三个包均来自当前工作空间，GUI 可执行文件列表包含 `hand_web`。
三维模型可在[Web 上位机](gui.md)按需安装。
ROS 重建不会下载或更新该资源仓库。

在新终端[重新加载环境](quick_start.md#4-每个终端加载环境)，再次发现设备，确认能力及当前反馈后再发目标。
若生成的 ROS 接口不一致，只清理受影响的 build/install 产物，并一起重建消息包与消费者。

记录 Python 包版本与 ROS 2 源码提交，便于复现：

```bash
python -m pip show linkerbot-hand linkerbot-transport
git -C "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros" rev-parse HEAD
```

[返回总览](getting_started.md) · [English](../update.md)
