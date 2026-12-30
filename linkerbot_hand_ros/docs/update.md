# Update SDK and ROS

## Changes for Hand and Transport 2.1.1

- Install both SDKs together. The native bindings are incompatible across 2.1.0 and 2.1.1. Do not upgrade or roll back Transport alone.
- Remove `o30_tactile_batch_reads` from launch arguments and parameter files. The SDK now selects each populated finger and reads its tactile pages automatically.
- O30 exposes joint stop thresholds through the existing services. The default `command_rate_hz=0` selects a 2000 Hz dispatch limit on O30 CAN FD and 250 Hz otherwise. Set a positive value to keep an explicit limit. This does not change the polling rate.
- The Web test holds the initial measured pose and waits for each confirmation. Diagnostics separate command dispatch, feedback and active reads. The CLI benchmark fails if more than 1% of accepted commands are superseded.

## Update the workspace

Stop target publishers, deactivate/cleanup drivers and exit their processes before updating.
Keep local changes; if switching or fast-forwarding fails, resolve the branch state before continuing.
Do not reset a working tree to bypass the error.

Choose the distribution matching your OS using the [installation guide](quick_start.md#1-choose-a-ros-distribution-and-prepare-the-environment).
The commands below use separate venvs and workspaces per distribution; adjust paths for existing installations.
Use a separate workspace when changing ROS distributions; generated build/install artifacts cannot be shared.

Open a fresh terminal and load the build environment:
First set `export LINKERBOT_ROS_DISTRO=humble` or `export LINKERBOT_ROS_DISTRO=jazzy`.

```bash
source "/opt/ros/${LINKERBOT_ROS_DISTRO}/setup.bash"
source "$HOME/venvs/linkerbot-hand-${ROS_DISTRO}/bin/activate"
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')${PYTHONPATH:+:$PYTHONPATH}"
```

Update to 2.1.1 from PyPI and fast-forward the ROS 2 checkout. For [local wheels](quick_start.md#native-sdk-wheels),
set both file paths and replace the first command with `python -m pip install --force-reinstall "$TRANSPORT_WHEEL" "$HAND_WHEEL"`.

```bash
python -m pip install --upgrade 'linkerbot-transport[all]==2.1.1' 'linkerbot-hand==2.1.1'
python -m pip check
git -C "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros" switch main
git -C "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros" pull --ff-only origin main
```

Rebuild the workspace and downstream message consumers:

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

Confirm dependency checks pass, all three packages resolve to this workspace, and
the GUI executable list includes `hand_web`. Optional models are managed in the [Web console](gui.md).

Open fresh terminals and [load the environment](quick_start.md#4-load-each-terminal).
Rediscover devices and verify their capabilities and current state before sending targets.
If generated ROS interfaces are inconsistent, remove only the affected build/install outputs
and rebuild the message package and its consumers together.

Record the installed Python package versions and the ROS 2 commit:

```bash
python -m pip show linkerbot-hand linkerbot-transport
git -C "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros" rev-parse HEAD
```

[Back to overview](getting_started.md) · [简体中文](zh/update.md)
