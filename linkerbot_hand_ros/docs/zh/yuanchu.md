# O30 触觉：元触、TASHAN 与 JZG

ROS 驱动复用 Python SDK 的传感器描述符和轮询。在 ROS 节点和构建工具使用的 Python 环境中安装配套的 `linkerbot-hand`、`linkerbot-transport`。修改消息后请重新构建所有使用这些消息的包。使用 MiniCANFD 时，厂商库配置见 [MiniCANFD 连接说明](./manual_connection.md#minicanfd)。

## 首次构建与启动

在 ROS 仓库根目录执行以下命令。示例使用 Jazzy，其他发行版请替换路径。使用虚拟环境时，两终端均激活同一环境。

```bash
source /opt/ros/jazzy/setup.bash
python3 -m colcon build --packages-up-to linkerbot_hand_gui
source install/setup.bash
```

终端一在已加载工作区的环境中启动 O30 左手驱动。此预设使用 MiniCAN FD 设备 0、通道 0，仲裁速率 1 Mbit/s，数据速率 5 Mbit/s。先关闭占用同一适配器的其他驱动或采集程序。

```bash
ros2 launch linkerbot_hand_ros hand.launch.py model:=O30 side:=left \
  angles_hz:=0.0 force_hz:=10.0 identity_timeout_s:=5.0 \
  'transport_json:={"backend":"vendor_canfd","device_index":0,"channel_index":0,"nominal_bitrate":1000000,"data_bitrate":5000000}'
```

`force_hz` 按设备描述符请求全部已适配触觉字段，包括元触的 `xyz/xs/ys/zs/t`。`angles_hz:=0.0` 关闭角度轮询。

终端二进入同一仓库根目录，加载环境后单独启动 Web GUI：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch linkerbot_hand_gui hand_gui.launch.py
```

在浏览器打开 `http://127.0.0.1:7091`，选中设备并打开触觉面板。两个终端分别按 Ctrl+C 退出。检查话题时另开已加载同一工作区的终端。

## 三种传感器的话题

默认节点 `/linkerbot_hand` 下，共同的完整话题为 `/linkerbot_hand/state/tactile_sensors`，类型为 `linkerbot_hand_msgs/msg/HandTactileSensorState`。

- TASHAN_GATHER：`state/force_fn`、`state/force_ft`、`state/force_fd`、`state/force_px`。每指每字段一个标量；方向、接近数据不推断为力单位。沿用 `force_fn_hz/force_ft_hz/force_fd_hz/force_px_hz`。
- TSSP_JZG：`state/force_fn` 为法向点阵，`state/force_fns` 为设备报告的法向合力。阵列点数按设备描述，不固定为 70。沿用 `force_fn_hz/force_fns_hz`。
- TSSP_YC：`state/force_xyz`、`state/force_xs`、`state/force_ys`、`state/force_zs`、`state/force_t`。分别对应三轴点阵、三轴整指合力和触觉温度；新增频率参数均默认 0。温度不是电机温度，`zs` 不替代 `fns`。

字段话题类型为 `linkerbot_hand_msgs/msg/HandForceField`。仅实际收到的字段会有数据；发现阶段预建的话题不代表设备支持。话题前缀随节点名和命名空间变化。

## 消息结构与单位

每个字段包含五指的 `sensors`，通过 `sensor_name` 区分手指。

- `element_count`：元素个数。单标量为 1，点阵为实际点数。
- `component_count`：每元素分量数。元触 xyz 为 3，其他标量字段为 1。
- `raw`：元触每指按 `[Fx1,Fy1,Fz1,...,Fx19,Fy19,Fz19]` 排列，共 57 个数值。
- `valid_values`：每元素一个有效性标记。元触为 19 个标记，各自适用于该点的三个分量。
- `present=false`、`element_count=0`、空数组表示缺失，不是测量值为零。
- 原始数值不换算，`unit` 保留设备力单位。元触 `0.01N` 的原始值 100 对应 1 N；触觉温度字段单位 `degC`。未知单位不猜测。

完整话题的字段中同样有 `element_count/component_count`；还保留协议语义、数据类型、字节偏移、原始字节和传感器元数据。

## 频率和时间

同一触觉数据流按请求频率最大值共享读取。例如 xyz=10 Hz、t=1 Hz 时，温度随完整帧一起采集；这不构成独立的 1 Hz 温度发布限速。发布定时器扫描缓存，只在采样元数据变化时发布，各字段不会各自重复发送同一个物理读取请求。实际频率取决于总线和分片耗时。消息保留 SDK 样本时间、序号和连接代次；五指/分片顺序读取，不保证硬件同步。

## 订阅

在用于检查话题的终端执行：

```bash
ros2 topic echo /linkerbot_hand/state/force_xyz --qos-reliability best_effort
ros2 topic echo /linkerbot_hand/state/tactile_sensors --qos-reliability best_effort
ros2 topic hz /linkerbot_hand/state/force_xyz
```

TASHAN 和 JZG 可改为订阅其对应的字段话题。三类字段统一保留原始数值、有效性和采样元数据。
