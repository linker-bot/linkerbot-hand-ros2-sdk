# 快速开始

## 1. 选择 ROS 发行版并准备环境

Humble 和 Jazzy 是 ROS 2 的两个发行版。本仓库的同一份 `main` 源码支持两者，
无需切换 SDK 分支；连接、Topic、Service 和 Python 客户端的用法相同。
按操作系统选择下面一项，再执行共用的安装与构建步骤。

### Ubuntu 22.04：Humble

使用系统 Python 3.10。先按 [Humble 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
配置 apt 软件源，在当前终端选择：

```bash
export LINKERBOT_ROS_DISTRO=humble
```

### Ubuntu 24.04：Jazzy

使用系统 Python 3.12。先按 [Jazzy 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
配置 apt 软件源，在当前终端选择：

```bash
export LINKERBOT_ROS_DISTRO=jazzy
```

### 共用安装步骤

新部署使用与系统匹配的发行版；不要跨 Ubuntu 版本安装 ROS 二进制包。
使用系统 Python，虚拟环境通过 `--system-site-packages` 读取同一发行版的 ROS 包。
以下命令复用上方选择；每个发行版使用独立 venv 和工作空间。

```bash
sudo apt update
sudo apt install -y git can-utils python3-venv python3-rosdep \
  python3-colcon-common-extensions python3-setuptools python3-wheel \
  "ros-${LINKERBOT_ROS_DISTRO}-ros-base"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro "${LINKERBOT_ROS_DISTRO}"
source "/opt/ros/${LINKERBOT_ROS_DISTRO}/setup.bash"
/usr/bin/python3 -m venv --system-site-packages "$HOME/venvs/linkerbot-hand-${ROS_DISTRO}"
source "$HOME/venvs/linkerbot-hand-${ROS_DISTRO}/bin/activate"
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')${PYTHONPATH:+:$PYTHONPATH}"
python -m pip install --upgrade pip
```

colcon 复用 Ubuntu 提供的 setuptools/wheel，不要用 pip 升级这个构建环境中的 setuptools。

## 2. 安装 SDK，克隆 ROS 2 仓库

适配器驱动和 MiniCANFD 厂商库请按[接口说明](manual_connection.md)准备。
已有工作空间请按[更新指南](update.md)操作。

### 原生 SDK 安装包

Hand 和 Transport 2.1.1 的原生绑定有变化。两个包需一起安装，不能混用 2.1.0 和 2.1.1。
在已激活的虚拟环境中从 PyPI 安装：

```bash
python -m pip install --upgrade 'linkerbot-transport[all]==2.1.1' 'linkerbot-hand==2.1.1'
```

也可改用本地 wheel。将 `TRANSPORT_WHEEL`、`HAND_WHEEL` 设为配套的 2.1.1 文件路径。
完整 Transport wheel 须含手部原生绑定，并匹配主机架构和 Python 版本（Humble 为 cp310，Jazzy 为 cp312）：

```bash
python -m pip install --force-reinstall "$TRANSPORT_WHEEL" "$HAND_WHEEL"
```

任选一种方式安装后，检查依赖和所用型号：

```bash
python -m pip check
python -c 'from linkerbot_hand import SUPPORTED_MODELS; print(SUPPORTED_MODELS)'
```

Web 与驱动共用 SDK。同一环境还运行 Arm ROS 2 时，按[机械臂安装说明](https://github.com/linker-bot/linkerbot-arm-ros2-sdk/blob/main/docs/INSTALLATION.md#paired-sdk)确认机械臂驱动也支持 Transport 2.1.1，才能共用一份含 Arm 和 Hand 绑定的完整 Transport wheel。若两个驱动要求的版本不同，请使用独立虚拟环境。

只需克隆 ROS 2 仓库：

```bash
mkdir -p "$HOME/linkerbot_${ROS_DISTRO}_ws/src"
cd "$HOME/linkerbot_${ROS_DISTRO}_ws/src"
git clone --branch main --depth 1 \
  https://github.com/linker-bot/linkerbot-hand-ros2-sdk.git linkerbot-hand-ros
```

## 3. 构建并验证

在已加载 ROS 和 venv 的终端构建。rosdep 根据三个包的声明安装系统依赖，
包括 Web 服务的 Python 依赖。可在页面内按需安装三维模型。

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

确认 rosdep 检查成功，三个 `ros2 pkg prefix` 均指向当前工作空间；GUI 可执行文件列表
应包含 `linkerbot_hand_gui hand_web`，消息定义应正常显示。以上检查不连接设备或打开图形窗口。
rosdep 的实际错误必须处理，单独的 `pkg_resources` 弃用警告不代表失败。
构建命令显式指定当前 Python，避免 CMake 选择与 ROS ABI 不匹配的解释器。
`PYTHONPATH` 也让系统自带的 `ros2 launch` 能找到虚拟环境中的 SDK。

## 4. 每个终端加载环境

安装与构建完成后，每个新终端按对应发行版执行一组。

**Humble（Ubuntu 22.04）**：

```bash
export LINKERBOT_ROS_DISTRO=humble
source /opt/ros/humble/setup.bash
source ~/venvs/linkerbot-hand-humble/bin/activate
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')${PYTHONPATH:+:$PYTHONPATH}"
source ~/linkerbot_humble_ws/install/setup.bash
```

**Jazzy（Ubuntu 24.04）**：

```bash
export LINKERBOT_ROS_DISTRO=jazzy
source /opt/ros/jazzy/setup.bash
source ~/venvs/linkerbot-hand-jazzy/bin/activate
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')${PYTHONPATH:+:$PYTHONPATH}"
source ~/linkerbot_jazzy_ws/install/setup.bash
```

可用 `echo "$ROS_DISTRO"` 和 `python --version` 核对：Humble 应为 `humble` / Python 3.10，
Jazzy 应为 `jazzy` / Python 3.12。一个终端只加载一个发行版；切换时打开新终端，
分别使用对应的 venv、工作空间和构建产物。两者加载后均按下一节启动驱动、读取状态。

需要 O6 可视化时，另按 [Web 上位机](gui.md)准备模型资源；命令行使用无需下载资源。

## 5. 连接一只手

先[准备通信接口](connection.md)，给设备上电，在扫描范围内仅连接一只手，然后启动：

```bash
ros2 launch linkerbot_hand_ros hand.launch.py discover:=true
```

限定接口可追加 `channels:=can0`。未找到、找到多个或身份不完整时会报错；
多手及厂商适配器见[自动发现](discovery.md)。发现和激活会读取身份与状态，不发送运动目标。

在另一个终端加载相同环境，读取：

```bash
ros2 lifecycle get /linkerbot_hand
ros2 topic echo --once --qos-reliability best_effort /linkerbot_hand/state/angles
```

应看到 `active`、`设备身份已验证` 和角度 meta.sequence > 0，并检查采集时间和连接代次。数组顺序来自 client.joint_names；迁移说明见[消息字段](messages.md)。

## 6. 结束或继续

先停止业务节点发送目标，再释放驱动连接：

```bash
ros2 lifecycle set /linkerbot_hand deactivate
ros2 lifecycle set /linkerbot_hand cleanup
```

最后在 launch 终端按 Ctrl+C。deactivate 只停止命令与轮询，cleanup 才关闭连接。
接下来查看[型号功能](models.md)、[控制示例](examples.md)或 [Web 上位机](gui.md)。

[返回总览](getting_started.md) · [English](../quick_start.md)
