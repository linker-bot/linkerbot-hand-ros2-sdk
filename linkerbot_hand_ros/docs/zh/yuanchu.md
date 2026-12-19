# O30 触觉：元触、TASHAN 与 JZG

ROS 驱动复用 Python SDK 的传感器描述符和轮询。按[快速开始](quick_start.md)在 ROS 节点和构建工具使用的同一 Python 环境中安装 `linkerbot-hand`。修改消息后请重新构建所有使用这些消息的包。使用 MiniCANFD 时，厂商库配置见 [MiniCANFD 连接说明](./manual_connection.md#minicanfd)。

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

默认节点 `/linkerbot_hand` 下，各物理量使用 `state/force_<字段>`，消息类型按字段区分。传感器型号、静态触点布局和可读字段通过 `get_sensor_info` 服务获取。

- TASHAN_GATHER：`state/force_fn`、`state/force_ft`、`state/force_fd`、`state/force_px`。每指每字段一个标量；方向、接近数据不推断为力单位。沿用 `force_fn_hz/force_ft_hz/force_fd_hz/force_px_hz`。
- TSSP_JZG：`state/force_fn` 为法向点阵，`state/force_fns` 为设备报告的法向合力。阵列点数按设备描述，不固定为 70。沿用 `force_fn_hz/force_fns_hz`。
- TSSP_YC：`state/force_xyz`、`state/force_xs`、`state/force_ys`、`state/force_zs`、`state/force_t`。分别对应三轴点阵、三轴整指合力和触觉温度；新增频率参数均默认 0。温度不是电机温度，`zs` 不替代 `fns`。

所有 `state/force_*` 使用 `HandForceField`：`header, rows, cols, layout, fields, sensors`。每指只有 `raw`；无效点为 `NaN`，空 `raw` 表示缺失，零值仍是有效读数。

## 消息结构与单位

`xyz` 带 `header`、数值形状 `rows=3`、`cols=19`、35 项物理触点 `layout`、`fields=[x,y,z]` 和 `sensors`。传感器槽位按低频描述顺序排列。通过 `get_sensor_info` 的 sensor_name 确认槽位，不在每条触觉样本重复名称。

- `raw`：元触每指按 `[Fx1,...,Fx19,Fy1,...,Fy19,Fz1,...,Fz19]` 排列，共 57 个原始数值，不补矩阵空位。
- 空 `raw` 表示该槽位缺少此字段，无效触点为 `NaN`，不把缺失或无效数据变成零。每个传感器槽位只包含 `raw`，不附带在线或有效布尔标志。
- 布局的 1 表示物理触点存在，与是否受力无关；元触 `rows=3`、`cols=19` 表示三轴 × 触点；`layout` 是独立的 5×7 物理掩码，其中 19 个 1 依次对应每个轴段的 19 个值。
- 原始数值不换算，单位和分量数由配套低频内部描述供 Web 使用。元触 `0.01N` 的原始值 100 对应 1 N；触觉温度字段单位 `degC`，未知单位不猜测。

不再重复发布完整 descriptor、原始字节、字节偏移或矩阵/合力兼容话题。详见[触觉与传感器信息](force.md)。

## 频率和时间

同一触觉数据流按请求频率最大值共享读取。例如 xyz=10 Hz、t=1 Hz 时，温度随完整帧一起采集；这不构成独立的 1 Hz 温度发布限速。发布定时器扫描缓存，只在采样元数据变化时发布，各字段不会各自重复发送同一个物理读取请求。实际频率取决于总线和分片耗时。新版消息的 `header.stamp` 保留 SDK 样本时间；五指/分片顺序读取，不保证硬件同步。

## 订阅

在用于检查话题的终端执行：

```bash
ros2 topic echo /linkerbot_hand/state/force_xyz --qos-reliability best_effort
ros2 topic echo /linkerbot_hand/state/force_xyz --qos-reliability best_effort
ros2 topic hz /linkerbot_hand/state/force_xyz
```

TASHAN 和 JZG 可改为订阅其对应的字段话题。三类字段统一保留原始数值、有效性和采样元数据。
