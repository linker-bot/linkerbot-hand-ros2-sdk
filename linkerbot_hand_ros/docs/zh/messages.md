# 消息字段

按[快速入门](quick_start.md)安装配套 SDK，确保支持 `SampleTimestamp`、raw/meta、时钟注入及 RS485 发现。[CI 依赖清单](../../../.github/ci-dependencies.json)列出了兼容性测试采用的 Transport 和 Hand 具体提交。

消息包、驱动、Web 和业务节点必须用同一套 ROSIDL 定义构建。3.0 是破坏性消息升级：停止旧节点，在新工作区一起重建三个包及下游消费者，不能混用旧 install。查询完整定义：

```bash
ros2 interface show linkerbot_hand_msgs/msg/HandJointState
ros2 interface show linkerbot_hand_msgs/msg/HandForceField
```

## 默认状态

`GetSensorInfo` 响应现为 `success`、`sensors`、`error_code`、`message`，删除 `connection_generation`。消息包、驱动、Web 及生成的服务客户端需要一起重建；驱动仍拒绝读取期间发生连接切换的传感器信息。

角度 `HandJointState` 和实测速度、电流、转矩、温度、电压 `HandStateTelemetry` 依次包含 `header`、`unit`、`raw`。`unit` 为字符串，直接取自 SDK 样本，未知为空字符串，不换算数值。身份话题及 `get_device_info.info` 不带 `meta` 或 `header`。各查询独立，没有新样本就不重发缓存。

公共采样消息不再携带 `sequence`、`connection_generation`，删除 `HandTelemetry` 与 `SampleMetadata`；转矩、电压订阅改用 `HandStateTelemetry`，与消息包一并重建。逐通道计数和连接隔离继续在内部维护，仿真时刻 0 仍是合法时间。`HandStallProtectionState` 包含 `header`、`detection_times[]`、`thresholds[]`、`hold_currents[]` 以及各数组对应的 `*_unit` 字符串；时间戳取所包含参数最早的采集时间，不支持的 thresholds 为空。查询服务保留已有的扁平数组与 header。

采集时间直接复制 SDK 的 sec/nanosec。使用内置传输时，配套的 Hand 2.1.0 SDK 会把 C++ 收帧时刻映射到 ROS 时钟。暂停 `/clock` 时采集时间保持不动（包括零时刻），轮询和超时仍按单调时钟运行。切换 `use_sim_time` 或时间回拨时取消角度回写，等待新样本后再发布。驱动保留最近 1,024 次时钟更新；无法确定采集时间的延迟样本标为不可用，不会改用发布时间。

Web 必须使用与驱动一致的 `use_sim_time`，跨主机需同步时钟。消费者根据采集时间及通道能力中的 stale_after_s 判定新鲜度，重连后清理旧缓存。

## 设备身份与内部布局

设备身份只从 `~/device_info` 输出，不在另一棵能力树重复。缺失字符串为空，版本只保留 `text`；必要的数值存在标记保留。

删除公共 `~/capabilities` 与 `HandCapabilities`。`HandCommandClient` 和 Web 自动使用紧凑的内部设备描述，保留实际控制范围、关节顺序、触觉布局及连接隔离信息。它是配套组件之间的内部接口，仍可在 ROS 图中看到，不作为用户能力目录。业务可使用 `client.model`、`client.joint_names`、`client.is_ready()`；序列号、版本直接读取 `device_info`。旧能力订阅方需要迁移并与消息包一并重建。

默认角度消息没有关节名称、percent、rad 及逐轴有效位。SDK 可显式调用 `get_angles(timeout=..., formats=("percent",))`；返回同一份 raw 及所请求转换。缺少任一必要映射时明确报不支持，不能填零。ROS 业务可复用 SDK 转换函数及型号转换器，Web 仅在展示时转换百分比。`publish_joint_states:=true` 可在 `~/joint_states` 发布 `sensor_msgs/msg/JointState`。当前按约定将原始值直接放入 `position`（这些型号为 0～255），不是弧度；`header.stamp` 与 `~/state/angles.header.stamp` 的角度采样时间一致，`name`、`velocity`、`effort` 均为空。数组沿用型号关节顺序，不能直接交给要求真实物理角度的消费者。

`~/get_angles`（`linkerbot_hand_msgs/srv/GetRawValues`）按 `timeout_s` 单次读取实测角度，成功时返回采样时间、单位和按关节顺序排列的 `raw`。它不修改轮询计划，在 `angles_hz=0` 时也可用。读取设定目标仍使用设备支持的 `~/get_configured_angles`。

## 触觉与故障

所有 `state/force_*` 使用 `HandForceField`：`header, rows, cols, units, layout, fields, sensors`。每指只有 `raw`；无效点为 `NaN`，空 `raw` 表示缺失，零值仍是有效读数。

删除重复的 tactile、tactile_sensors、normal_force_resultant 和 state/force 话题及六个对应消息类型；迁移到 force_fn、force_fns 或对应语义字段。独立字段更新不会给旧矩阵盖新时间，FnS 不从 Fn 求和伪造。详见[触觉数据](force.md)。

O30 HOP 0.0.4 的 `~/state/faults` 使用 `HandFaultState`：`header.stamp` 保留采集时间，`joints[]` 中每个 `HandJointFault` 含 `joint_name`、故障标识 `codes[]` 和对应中文解释 `descriptions[]`，不发布原始字节。正常关节仍占一个位置，两个列表为空。使用 best-effort、深度 1，同一采样只发布一次。

标准 `/diagnostics` 的 `<驱动全名>: faults` 继续提供摘要；没有样本或过期为 STALE，未知故障不能当成正常。采集由 `faults_hz` 控制，`diagnostic_rate_hz` 控制诊断发布。两种输出共享缓存，不额外查询设备；`publish_rate_hz=0` 暂停状态发布时，故障诊断仍继续更新。

## 命令摘要

命令仍用 client_id/user_sequence 或服务返回的 command_id 关联，保留 stage、sent_frames 和错误。transitions 默认空；显式设置 `publish_command_history=true` 后生成诊断历史，测频工具自动启用。接受、派发、ACK 均不代表机械到位。

[返回总览](getting_started.md) · [English](../messages.md)

## 配置接口

九类配置状态话题删除，使用已有 `GetRawValues` 服务读取；六类配置命令话题及其
`HandCommandClient` 配置发布方法统一迁到 `SetRawValues` 服务。实时 raw 与触觉消息结构
不变，完整替代关系见 [API 迁移](ros_api.md#配置接口迁移)。保留的 `state/stall_protection`
是保护参数快照，不是故障事件；使用可靠锁存、深度 1，方便晚订阅者获取最近有效回显。
使用时仍检查原采集时间和连接代次，不能把历史快照当作本次连接的硬件回读。

## 当前接口升级

在加载 ROS Jazzy underlay 后，使用同一版本源码重新构建消息包、驱动、GUI 及外部订阅者，再加载统一工作区的 `install/setup.bash`；不要混用旧 overlay。回退也要整套回退源代码及构建产物。新版实时消息使用原采集时间，但不再携带序号或连接代次，无法仅凭消息识别所有重连前迟到样本。

`ForceSensorValue` 已删除 `online`，仅保留 `raw`。消息定义改变后，需要在同一版本下重新构建消息包、驱动、Web 和下游订阅端；不混用新旧生成类型。查询失败仍走已有错误和诊断，不增加部分成功机制。

## SDK 单位透传

普通数值状态的 `unit` 从 SDK 样本复制；`GetRawValues` 响应也返回 `unit`。关节受力停止参数快照和 `GetStallProtection` 响应使用 `detection_times_unit`、`thresholds_unit`、`hold_currents_unit` 分别说明各数组单位。

高频 `HandForceField.units[i]` 对应 `sensors[i]`，字段位置紧邻 `rows/cols`。低频 `get_sensor_info` 中每个传感器的 `units[j]` 对应 `fields[j]`。未知项保留空字符串，不压缩数组；ROS 与 Web 不按手型或字段名称猜测单位。

本轮先定义字段并沿用 SDK 已有单位，后续再补各型号的单位与标度。`unit` 从 uint8 改为 string，且消息和服务新增字段，必须一起重建消息包、驱动、Web 与下游节点。
