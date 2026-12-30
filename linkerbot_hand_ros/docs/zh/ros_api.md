# ROS 2 API 参考

默认节点名为 `/linkerbot_hand`。关节顺序见各型号指南或 `HandCommandClient.joint_names`；范围由客户端和驱动自动校验，ROS 不维护第二份型号表。

多设备入口会在同一进程中创建多个 `/namespace/linkerbot_hand`，每个节点的 Topic、Service
和 Lifecycle 名称都位于自己的 namespace。相同物理 transport key 只在这个进程内共享
runtime 和总线仲裁；独立进程不共享。
当前维护范围为一条物理 CAN/CAN FD 通道一只手，随包示例中 L6 左手使用 `can0`、
O6 右手使用 `can1`。共享 runtime 是资源机制，不代表支持同通道多手；namespace
只区分 ROS 实体，不隔离设备报文。

## 设备信息与客户端

`~/device_info` 使用 `HandDeviceInfo`，以 reliable + transient local 发布型号、侧别、序列号和可读取的版本信息。缺失字符串为空，版本只保留 `text`。`reported_side` 是设备报告的侧别，区别于配置侧别。

`HandCommandClient` 自动读取驱动的内部描述，校验控制范围和生命周期。业务通过 `model`、`joint_names`、`is_ready()` 使用客户端；不需要查看实际字段话题树。内部描述只供配套客户端和 Web 对接，不能与旧版消息包混用。

连续通信失败只暂停相应自动轮询，保留原错误与请求频率；主动读取或重新应用计划可重试。明确的固件拒绝仍返回不支持。

## 角度命令

Topic：`~/command/angles`

类型：`linkerbot_hand_msgs/msg/HandJointCommand`

```text
uint64 client_id
uint64 user_sequence
builtin_interfaces/Time publisher_stamp
uint8 representation
float64[] values
```

- `client_id`：发布者实例的非零关联标识，与 `user_sequence` 共同构成命令键。
- `publisher_stamp`：发布者 ROS 时钟下的发送时刻；`HandCommandClient` 自动填写。
- `REPRESENTATION_PERCENT=1`：严格 `0..100`。屈伸轴为 0 弯曲、100 伸直；方向轴按
  该型号百分比方向说明 解释。
- `REPRESENTATION_RAW=2`：设备协议原值，不做 percent、方向、LUT 或物理单位转换。
- 长度必须等于 当前设备关节数量，整数 raw 通过 ROS float64 传输时必须是整数形式。

发送目标见[O6 命令示例](examples.md#发送一个-o6-角度目标)。

命令行未填写 `publisher_stamp` 时该字段为零，因此不能计算发布到驱动接收延迟；正式控制与
性能测试应使用 `HandCommandClient`。并行发布者必须使用不同的非零 `client_id`。

## 其他命令

以下 Topic 使用 `linkerbot_hand_msgs/msg/HandRawCommand`，同样包含 `client_id`、
`user_sequence`、`publisher_stamp` 和 `raw[]`：

| Topic | SDK 语义 |
| --- | --- |
| `~/command/speeds` | configured speed，不等于实测速度 |
| `~/command/current_limits` | 电流上限，不等于真实扭矩 |
| `~/command/torques_limits` | 支持该能力机型的转矩限制原值 |
| `~/command/torques` | 设备协议支持的转矩/输出原值，含义依型号，不统一表示已校准 N·m |

驱动 active 后只创建 设备支持的订阅。命令 Topic 使用
best-effort + keep-last(1)，不保证每条发布都进入 SDK。SDK 中角度、速度、电流上限、
转矩上限使用独立 latest slot；L6 力矩输出/模式使用有界 FIFO。加速度、运动时间、限位补偿和控制增益仅通过下方可靠服务配置，进入 SDK 后仍使用原有有界 FIFO。

## 命令阶段

Topic：`~/command/status`

类型：`linkerbot_hand_msgs/msg/HandCommandStatusBatch`，reliable QoS。每次消息的
`statuses[]` 最多包含 512 条发生变化的 `HandCommandStatus`，调用方必须逐条遍历。

| stage | 精确定义 |
| --- | --- |
| `ACCEPTED=1` | 参数、能力和生命周期校验通过，进入 SDK 有界调度器 |
| `DISPATCHED=2` | transport 对该命令全部请求帧实际 send 成功 |
| `ACKNOWLEDGED=3` | 设备协议返回可关联的明确正向 ACK |
| `FAILED=4` | 编码、发送、超时、协议拒绝、断线或通信失败 |
| `SUPERSEDED=5` | transport claim 前被同类新目标覆盖，确认未发送 |

不支持设备 ACK 的型号 `ack_support=ACK_UNSUPPORTED`，成功终态为 `DISPATCHED`。
任何 stage 都不表示机械到位。用 `(client_id, user_sequence)` 将业务目标与 status 对应；
`command_id` 是 SDK 内部命令标识。`publisher_stamp` 原样回传发布时刻，
`driver_received_stamp` 是驱动 callback 入口时刻。`transitions[]` 默认空，显式启用 `publish_command_history=true` 后保留各阶段历史；测频工具自动启用。统计 DISPATCHED 必须检查完整历史，不能用最终 ACKNOWLEDGED 代替。

### L6 力矩输出/模式

`HandCommandClient.set_torques(values)` 向 `~/command/torques` 发布六个整数原值，
顺序取本型号关节顺序。L6 `0x03` 接受 `0..255`：逐关节的 0 选择位置模式，`1..255`
选择力矩模式及输出。这些是协议 count，不是已校准 N·m，也不是电流上限。

进入 SDK 后使用共享的有界配置/操作 FIFO，返回位置模式的 0 不能被后续力矩目标覆盖。
ROS Topic 仍为 best-effort、depth 1，因此 FIFO 不保证每条 DDS 发布都被接纳；已接纳
命令通过 command status 关联。SDK 在发送前等待 20 ms，发送后任一轴为 0 时等待
150 ms，否则等待 20 ms，负责模式切换间隔；ROS 不新增另一套定时控制。

合法写回包可能包含之前的输出/模式值，ACK 只确认交换成功，不证明回包等于目标。
`~/state/torques` 保留真实回包；`torques_hz` 控制 SDK 新鲜回读，也可在 SDK 使用
`get_torques()` 主动查询，当前没有 ROS ~/get_torques 服务。状态只带 header/unit/raw；数值语义见本型号协议说明。回读反映输出/模式原值，不能称为实测物理力矩。电流上限 0x02 与
实时电流 `0x36` 继续使用各自独立通道。

## 角度状态

Topic：`~/state/angles`

类型：`linkerbot_hand_msgs/msg/HandJointState`

- raw[]：设备原始角度，顺序与低频 client.joint_names 一致。
- header：SDK 采集时间；unit：字符串，由 SDK 提供，未知为空。没有新采样就不重复发布。

默认不传 percent/rad 和逐轴有效位，派生值显式转换；可选 `~/joint_states` 当前只填 raw position 和采样时间戳，name/velocity/effort 为空，position 不是弧度。完整语义与迁移见[消息字段](messages.md)。

## Telemetry 与触觉

通用协议 raw 状态统一使用 `linkerbot_hand_msgs/msg/HandStateTelemetry`：

```text
header, unit, raw[]
```

可能出现的状态 Topic：

- `~/state/measured_speeds`
- `~/state/currents`
- `~/state/torques`
- `~/state/temperatures`
- `~/state/voltages`

原始值的单位说明见型号协议文档。ROS 不将 count 自动换算为 RPM、mA、N.m；
协议字段本身以 mA 表示时 raw 数字才直接是 mA。

触觉只发布 force_*；低频布局与型号通过 ~/get_sensor_info 获取，见触觉指南。

普通触觉、XYZ、合力与温度字段均通过 `HandForceField` 发布；点阵、descriptor、FnS、字段有效性及共享查询见
[触觉指南](force.md)。消息结构见[消息包说明](messages.md)。

<a id="o30-tashan_gather-单值字段"></a>
O30 TASHAN_GATHER 提供 fn/ft/fd/px 单值，按实际 descriptor 和 `valid_values` 使用，
不由 ROS 推断物理单位或生成 FnS。

标准 `/diagnostics` 的 `<驱动全名>: faults` 保留故障摘要和过期状态。O30 HOP 0.0.4 还通过 `~/state/faults`（`HandFaultState`）发布全部 20 个关节的故障标识和中文解释，包含正常关节。持续采样需设置 `faults_hz > 0`，详见 [O30 示例](o30.md#查询全手故障清错与清错后发送角度)。

## 关节受力停止参数

`~/state/stall_protection` 使用 `HandStallProtectionState`，按设备能力保存关节受力停止时间（`detection_times`）、
关节受力停止阈值（`thresholds`）和关节受力停止电流（`hold_currents`）的原值及单位。协议范围不等于已验证安全范围；
`safety_range_verified=false` 时不要做极限写入。

L20Lite C5/C6/C7 分别对应关节受力停止阈值、关节受力停止时间和关节受力停止电流：三个 setter 服务均可用，
使用同一 FIFO 配置队列。每项只有两组写回显都通过校验才成为有效状态；
该型号没有主动读取配置的协议契约，不创建 `~/get_stall_protection` 服务。
`~/state/stall_protection` 保留各字段的有效性和原始回显时间，不发送补充查询。

## 管理服务

| Service | 类型 | 说明 |
| --- | --- | --- |
| `~/get_sensor_info` | `GetSensorInfo` | 传感器类型、布局和字段；会话内复用静态缓存 |
| `~/can_configuration` | `ConfigureCAN` | 读取、切换模式/BRS 或显式保存通信配置 |
| `~/set_accelerations`、`~/set_motion_times` | `SetRawValues` | 异步接纳配置，最终结果看 command status |
| `~/get_device_info` | `GetDeviceInfo` | 主动刷新身份和全部支持版本字段 |
| `~/get_stall_protection` | `GetStallProtection` | 在同一超时期限内读取支持的关节受力停止参数；配套 SDK 的 O30 返回全部三项 |
| `~/get_stall_detection_times` | `GetRawValues` | 读取关节受力停止时间原值 |
| `~/get_stall_thresholds` | `GetRawValues` | 读取关节受力停止阈值原值 |
| `~/get_stall_hold_torques` | `GetRawValues` | L6 RS485：读取关节受力停止电流原值，服务沿用历史名称 |
| `~/get_configured_speeds` | `GetRawValues` | 配置速度；按设备信息设备或读取写入回包/本地命令缓存 |
| `~/get_configured_accelerations` | `GetRawValues` | 配置加速度 |
| `~/get_current_limits` | `GetRawValues` | 电流上限；按设备信息设备或读取写回包/本地命令缓存，L20 不提供 |
| `~/get_torques_limits` | `GetRawValues` | 支持该能力机型的转矩限制配置 |
| `~/get_motion_times` | `GetRawValues` | 运动时间配置 |
| `~/set_stall_detection_times` | `SetRawValues` | 非阻塞提交关节受力停止时间原值 |
| `~/set_stall_thresholds` | `SetRawValues` | 非阻塞提交关节受力停止阈值原值 |
| `~/set_stall_hold_currents` 或 `~/set_stall_hold_torques` | `SetRawValues` | 非阻塞提交关节受力停止电流原值；L6 RS485 使用后者 |
| `~/get_limit_compensations` | `GetRawValues` | 主动查询限位补偿原值 |
| `~/set_limit_compensations` | `SetRawValues` | 非阻塞提交 FIFO 配置，明确返回接纳或队列满 |
| `~/get_position_kp`、`~/get_position_kd`、`~/get_torque_kd` | `GetRawValues` | L6 按需查询增益原值 |
| `~/set_position_kp`、`~/set_position_kd`、`~/set_torque_kd` | `SetRawValues` | L6 增益有界 FIFO 接纳，异步等待协议确认 |
| `~/save_parameters` | `SubmitCommand` | 设备支持时持久化配置；有协议 ACK 的设备等待明确确认 |
| `~/clear_faults` | `SubmitCommand` | 独立有界 FIFO 的清错命令 |
| `~/force_set_angles` | `ForceSetAngles` | O30 HOP 0.0.4：清错应答后发送一次角度，合用一个命令 ID，不额外查询或重试 |
| `~/enable` / `~/disable` / `~/calibrate` | `SubmitCommand` | 设备支持时提交 |
| `~/recover` | `Recover` | 重新验证身份、清旧目标并读取 baseline 的安全恢复 |

```bash
ros2 service call /linkerbot_hand/get_device_info \
  linkerbot_hand_msgs/srv/GetDeviceInfo '{timeout_s: 0.2}'
ros2 service call /linkerbot_hand/clear_faults \
  linkerbot_hand_msgs/srv/SubmitCommand '{}'
```

O6 旧版 CAN 协议使用 `C5` 设置关节受力停止阈值、`C6` 设置关节受力停止时间、`C7` 设置关节受力停止电流。
ROS 只收发原值。当前资料给出的阈值和时间换算比例分别为 `1000/255 mA/count` 和 `10 ms/count`，电流换算比例尚未验证。
写入成功后如需掉电保留，先等
对应 command status 到达 `ACKNOWLEDGED`，再调用 `save_parameters` 并等待它的 ACK；该操作
不会自动重启设备。

主动读取在独立、有界 admin worker 中执行，不阻塞控制 callback。setter/离散服务的
`accepted=true` 仅表示进入 SDK，后续阶段看 `/command/status`。服务错误通过稳定
`error_code` 返回，调用方不能解析 message 文本分类。

在 SDK 接纳前被拒绝的 Topic 命令可能只记入 diagnostics，没有 command handle 或状态消息。
需要逐次确认接纳时使用可靠 setter 服务；服务命令 `client_id=0`，按响应的 `command_id`
关联状态。Topic 命令按 `(client_id, user_sequence)` 关联。inactive 返回 `device_not_ready`。

## 按需读取配置与限制状态

`GetRawValues` 入口在 configure 时按 通道支持情况 创建，在 active 时调用。
有写命令不代表有可读通道。主动查询更新 SDK 缓存并通过服务响应返回，不再发布重复的配置状态话题；
订阅 Topic 不查询设备，服务读取也不会启用轮询或发送配置写命令。

| `read_mode` | 行为 | 示例 |
| --- | --- | --- |
| `query` | 请求调用之后的新设备样本 | O6 配置速度/加速度、O30 电流限制 |
| `command_response` | 返回有效设备写回包，不产生 I/O | L6 配置速度、O6 电流限制、L20Lite 配置 |
| `command_cache` | 返回本地命令缓存，不是设备实时回读 | L30-J 配置速度/电流限制（发送后）；L30-Z 配置速度/扭矩（确认后） |

先检查 `success`，再读取响应顶层的 `raw` 数组。`header.stamp` 是样本原始采集时间，读缓存时不会刷新。
`GetStallProtection` 返回顶层数组 `detection_times`、`thresholds` 和 `hold_currents`，时间戳取所返回样本中最早的采集时间。
不支持阈值时 `thresholds` 为空，不参与时间戳计算。`frame_id` 留空，失败响应的时间戳为零。响应 `message` 说明是否查询了设备，错误分类使用 `error_code`。
ROS 不做物理单位换算。

电流与转矩接口保持独立：

- 实时电流用 `current_hz` 与 `state/currents`，不会填充或替换电流限制缓存。
- O6 `get_current_limits` 保留完整写回包，回值允许不同于目标。其来源为
  设备写回包缓存，不是实时电流或主动限制查询。
  同代次内后续写入失败时，已有有效回包仍可读取，但不证明失败目标生效；恢复后须有新完整回包。
- L20 没有限制回读。L20Lite 速度/电流限制命令收齐两组有效回复才 ACK，
  配置缓存与实时速度/电流独立。
- O30 支持电流限制（`0x04`）。
  O30 不注册转矩、转矩限幅、加速度、关节电压及运动时间的端点；将 `torques_hz` 或 `voltage_hz` 设为正数会被拒绝。
- L6 `command/torques` 是上文定义的输出/模式命令。

各型号设置与操作见[型号指南](models.md)。L20Lite 为关节受力停止参数提供三项设置服务和可靠锁存的
`state/stall_protection` 参数快照，支持晚接入订阅者读取最近有效回显；
没有 `get_stall_protection`；`hold_currents` 为关节受力停止电流字段。

| 失败条件 | 结果 |
| --- | --- |
| 缓存尚无有效样本 | `unsupported_operation` 与无效状态，不代发写命令制造样本 |
| 可选查询已被当前固件能力降级 | `unsupported_firmware`，端点保留 |
| inactive 或关闭中 | `device_not_ready` |
| timeout 非法 | `validation` |
| SDK 超时/协议错误 | 保留稳定 SDK 错误码 |

`timeout_s` 须有限且为正，并为 `shutdown_timeout_s` 留出 worker 结束余量。
查询与命令共用设备/总线调度，应在总线预算内按需调用。

## L6 控制增益

`position_kp`、`position_kd`、`torque_kd` 仅提供可靠 setter 服务和主动 getter，
不再提供命令 Topic 或配置状态话题。范围与原值解释见[型号功能](models.md#l6)。写入共用有界 FIFO，
`accepted` 表示接纳；后续协议结果看 command status，不隐式换模式或保存，无增益轮询参数。

## L6 限位补偿

`limit_compensations` 使用六个 0..255 原值，物理比例和方向未知。
通过 `set_limit_compensations` 服务提交配置，`get_limit_compensations` 主动查询并返回配置，
不再发布配置状态话题。六字节精确回显才确认 ACK，不自动保存。

## Diagnostics

`/diagnostics` 只映射 `get_health()` 缓存，至少包含：连接状态、连接代次、identity verified、
最后成功收发/事务时间、连续错误、最近错误码、重连次数、命令 pending/覆盖计数、各状态
requested/achieved Hz、`completed_reads`、角度命令反馈数、有效反馈数、反馈策略、
deadline/timeout/age、通道 `paused`，以及 transport 帧、字节、route miss 和总线错误。

自动轮询连续 3 次失败只暂停对应通道，保留请求频率和原错误；成功主动读取或重新应用
相同轮询计划可恢复。Web 通信诊断显示暂停状态，重新点击应用查询频率可重试。
`transport_bus_errors` 直接来自 Transport 缓存，SocketCAN 约每秒采样内核接口累计值；
接口重置可能使其回退。MiniCANFD 等无同口径统计来源时为 `none`，Web 显示“未提供”，不填 0。
未知软件异常保持 `internal` 分类及原因。

读取 diagnostics 不产生 CAN 查询。需要新 fault 样本时设置 `faults_hz`；
ROS 不把 health timer 变成故障轮询器。

## 发布规则和 QoS

| 接口 | Reliability | Durability | Depth |
| --- | --- | --- | --- |
| 命令、状态与触觉 | best effort | volatile | 1 |
| command status | reliable | volatile | 32 |
| device info、内部描述、关节受力停止参数快照 | reliable | transient local | 1 |

`~/` 相对驱动节点展开，默认 `/linkerbot_hand`；状态订阅须兼容 best-effort。
SDK 缓存变化唤醒独立发布线程，每个连接代次中的新 sequence 只发布一次。
年龄及过期状态由消费者或诊断计算，不为过期状态重复发布旧样本。`publish_rate_hz` 正值用于空闲缓存检查，
0 暂停 ROS 状态发布；polling=0 不清除缓存，也不阻止写回包更新。
生产 ROS 入口使用多线程 executor；等待规则见[客户端等待](client_waits.md)。

[返回总览](getting_started.md) · [English](../ros_api.md)

`~/get_sensor_info` (`GetSensorInfo`) returns cached static sensor type, occupancy and fields without live force acquisition; see [force](force.md). `diagnostics_verbose=false` selects concise diagnostics; full counters require true.

## 配置接口迁移

加速度、运动时间、限位补偿、`position_kp`、`position_kd`、`torque_kd` 统一通过对应的
`set_*` 服务（`SetRawValues`）提交，不再保留 `command/*` 或 `HandCommandClient` 的六个
配置发布方法。这是明确的客户端 API 变化：服务响应不是 `CommandPublication`，不能传入
原客户端的 `wait_for_terminal_status(user_sequence)`。

九个配置状态话题删除，读取改用已有的 `get_configured_speeds`、
`get_configured_accelerations`、`get_current_limits`、`get_torques_limits`、`get_motion_times`、
`get_limit_compensations`、`get_position_kp`、`get_position_kd`、`get_torque_kd`。
各服务仅在型号支持时存在。raw 角度控制、实测遥测与触觉订阅不变。

先订阅 `command/status` 并有界缓存近期状态，再提交服务命令；这样不会漏掉先于服务响应
到达的快速完成结果。服务命令 `client_id=0`，按响应 `command_id` 关联；`accepted` 仅表示
接纳，配置写入不隐式保存 Flash。示例见[客户端等待](client_waits.md)。

配置写入及离散命令服务与 Lifecycle 转换共享互斥回调组，提交与状态登记完成后才允许
停用；inactive 时的新请求返回 `device_not_ready`。这只保证 ROS 接纳顺序，
不代表设备已执行或完成机械动作。慢查询与恢复继续使用独立回调组。

## SDK 单位透传

普通数值状态的 `unit` 从 SDK 样本复制；`GetRawValues` 响应也返回 `unit`。关节受力停止参数快照和 `GetStallProtection` 响应使用 `detection_times_unit`、`thresholds_unit`、`hold_currents_unit` 分别说明各数组单位。

高频 `HandForceField.units[i]` 对应 `sensors[i]`，字段位置紧邻 `rows/cols`。低频 `get_sensor_info` 中每个传感器的 `units[j]` 对应 `fields[j]`。未知项保留空字符串，不压缩数组；ROS 与 Web 不按手型或字段名称猜测单位。

本轮先定义字段并沿用 SDK 已有单位，后续再补各型号的单位与标度。`unit` 从 uint8 改为 string，且消息和服务新增字段，必须一起重建消息包、驱动、Web 与下游节点。
