# 触觉数据

触觉状态由 SDK 采集，ROS 统一提供具名 force_* 字段。消息包、驱动和订阅方使用一致接口定义构建。

## 字段与支持性

每个字段发布到 `~/state/force_<字段>`，类型为 `HandForceField`。
例如 `/linkerbot_hand/state/force_fn` 和 `/linkerbot_hand/state/force_fns`。
ROS 只投影 SDK 缓存，不增加 CAN 查询。

| 字段 | 含义 | 旧协议 L6/O6、L30/O20 | L20Lite | O30 |
| --- | --- | --- | --- | --- |
| fn | 测点法向力 / 点阵原值 | 支持 | B1–B5 点阵 | 依实际 descriptor |
| fns | 法向汇总原值 | 不支持 | 0x20 五指标量 | 依实际 descriptor |
| ft | 测点切向力 | 不支持 | 不支持 | 依实际 descriptor |
| fts | 切向汇总原值 | 不支持 | 0x21 五指标量 | 依实际 descriptor |
| fd | 测点切向方向 | 不支持 | 不支持 | 依实际 descriptor |
| fds | 切向汇总方向 | 不支持 | 0x22 五指标量 | 依实际 descriptor |
| px | 接近感应 | 不支持 | 0x23 五指标量 | 依实际 descriptor |
| xyz | 测点三轴交错数值 | 不支持 | 不支持 | 依实际 descriptor |
| xs/ys/zs | 各轴合力 | 不支持 | 不支持 | 依实际 descriptor |
| t | 传感器温度 | 不支持 | 不支持 | 依实际 descriptor |

HOP L6/O6 依实际传感器 descriptor 判断，不套用旧协议列。本次连接的 HOP O6 同时提供 fn（每指40点）和 fns（每指1值），不能按型号名判断所有 O6 都没有 fns；应查看实际字段话题。

实际字段以已安装传感器描述符为准；未读取描述符前不能推断设备已安装哪些字段。Web 自动获取布局并展示有效字段，业务订阅实际需要的字段话题；不再提供公共能力目录或 `force_field_capability()`。

## 数值与布局

所有 `state/force_*` 使用 `HandForceField`：`header, rows, cols, units, layout, fields, sensors`。每指只有 `raw`；无效点为 `NaN`，空 `raw` 表示缺失，零值仍是有效读数。

配套客户端与 Web 从内部描述获取名称、单位、编码、分量数和矩阵行列。同名描述符多段保持原始顺序，独立字段按此顺序拼接。`xyz` 是三分量数值，Fn/Fd 不是 x/y 别名。

L20Lite fn/fns 是独立采集，拥有独立时间。O30 同一物理查询的字段共享采样身份；只更新 scalar 不会给旧矩阵盖新时间。统计物理查询不得累加共享字段的频率。

## 单一数值出口

删除重复的 state/tactile、state/tactile_sensors、state/normal_force_resultant、state/force 及六个对应消息类型；分别使用 force_fn、force_fns 或对应字段。没有订阅者时不构建触觉消息，但不会更改用户设置的设备轮询频率。

L20V10（固件 >=1.0.10）当前已验证 HWK 使用 B0 查询型号、B1～B5 点阵尾帧上报 fn/fns；旧固件保留原矩阵读取。TSSP_JZG/TSSP_HWK 的未明确大点阵分片尚不支持，不能套用 HWK 的 12×6 布局。

TASHAN_GATHER 的 fn/ft/fd/px 是各指四个单值；没有 FnS 就不伪造合力。元触 xyz/xs/ys/zs/t 按真实 descriptor 解释，矩阵显示布局不能改变原始分量顺序。独立 acquisition 只发布一次。详见[消息字段](messages.md)。

## 轮询频率

参数名称与 SDK PollingPlan 一致，默认均为 0：

```yaml
force_hz: 0.0
force_fn_hz: 20.0
force_fns_hz: 10.0
force_px_hz: 5.0
```

上例适用于 L20Lite，分别查询点阵、法向汇总和接近值。
`force_ft_hz/force_fts_hz/force_fd_hz/force_fds_hz` 同理；型号不支持的显式正频率
会被拒绝。字段为 0 仅表示不主动请求该字段，共享查询仍可能带回它。

`force_hz` 自动采集描述符触觉设备实际支持的全部已适配字段。例如 `force_hz=20`：
O30 塔山、JZG、HWK、元触都通过一次完整原生查询返回实际 descriptor 中的字段；
元触无需单独指定 `force_xyz_hz`。L20Lite 等旧协议保留原有默认行为，独立查询 fn 和 fns。
字段频率为 0 不会排除 `force_hz` 自动包含的字段。
不能同时设置正的 `force_hz` 与正的 `force_fn_hz/force_fns_hz`；
切换方式时用原子参数更新同时清零旧值。

具有 FnS 的 O30 布局中，`force_fn_hz=20, force_fns_hz=10` 只产生最高 20 Hz 的同一
查询。TASHAN_GATHER 使用 `force_fn_hz=10, force_ft_hz=20, force_fd_hz=15,
force_px_hz=5` 时也只产生最高 20 Hz 的同一查询，而非 50 Hz；返回实际 descriptor
中存在的字段，显式设置不支持字段的正频率会被拒绝。其他独立物理查询各自调度。
频率是请求目标，仍受 CAN 带宽及事务耗时限制。

`publish_rate_hz` 控制无新数据时缓存复查频率；设为 0 会停止 ROS 状态
发布。启用发布时，SDK 缓存变化立即唤醒状态发布线程。diagnostics 的
`force_<字段>_requested_hz/query_hz/achieved_hz`
分别记录字段请求、物理查询目标和实际样本频率，`query_channel` 标明共享关系。
不要把共享字段的频率或样本数相加估算总线负载；物理计数仍在 `channel_*` 中。

[返回总览](getting_started.md) · [English](../force.md)

## 单独查询传感器信息

```bash
ros2 service call /linkerbot_hand/get_sensor_info linkerbot_hand_msgs/srv/GetSensorInfo '{timeout_s: 1.0}'
```

返回 success、sensors、error_code、message。连接代次校验仍在内部执行，响应不再暴露连接计数。每个 sensor 的 sensor_name 标识槽位；sensor_type 为型号（未知为空字符串）；rows/columns/layout 是按行展开的静态 0/1 矩阵；fields 为已支持的数据字段名。未知布局 rows=columns=0、layout=[]，不代表没有受力。仅有类型、尚未支持数据分片的传感器 fields=[]，不承诺可读取其触觉。

```python
from linkerbot_hand_msgs.srv import GetSensorInfo

client = node.create_client(GetSensorInfo, "/linkerbot_hand/get_sensor_info")
client.wait_for_service(timeout_sec=2.0)
future = client.call_async(GetSensorInfo.Request(timeout_s=1.0))
# 在节点已有 executor 中等待 future；不要在单线程回调内阻塞等待。


def show_sensor_info(future):
    reply = future.result()
    if not reply.success:
        raise RuntimeError(f"{reply.error_code}: {reply.message}")
    for sensor in reply.sensors:
        layout = (
            [
                list(sensor.layout[r * sensor.columns : (r + 1) * sensor.columns])
                for r in range(sensor.rows)
            ]
            if sensor.rows
            else None
        )
        print(
            sensor.sensor_name, sensor.sensor_type or None, layout, list(sensor.fields)
        )


future.add_done_callback(show_sensor_info)
```

服务只读取缺失的低频信息，复用 SDK 缓存，不调用 get_force；未先查询信息时，正常 force 轮询仍会先完成一次识别。缓存按连接隔离，重连后重新发现；有信息不代表设备当前在线或样本新鲜。高频 force_* 不重复携带类型、名称和布局。

普通压感点阵的 `rows/cols` 是物理行列。L20 的 `force_fn` 对 SDK 的 12×6 数据转置后输出 6×12，`raw` 按行展开；其他型号取已确认的共用布局。没有可确认的共用点阵时为 0×0，单一标量为 1×1。元触 XYZ 的 `rows/cols` 为 3×19（三轴 × 触点），`raw` 为三个连续的 19 点轴段；`layout` 单独保留 5×7 的物理掩码。

所有 SDK 已确认支持的 XYZ 字段均创建话题，不限于元触 19 点。
有共用布局时，rows/cols 为 3×触点数，raw 按 `[全部 x, 全部 y, 全部 z]` 展开，
layout 保留物理触点掩码。布局未知或各指布局不一致时仍发布数值与 fields，
rows=cols=0、layout 为空；不根据触点数猜测布局。

单位来自 SDK：高频 `HandForceField.units[i]` 对应 `sensors[i]`，低频 `get_sensor_info` 的 `units[j]` 对应该传感器的 `fields[j]`。未知单位为空字符串，保留槽位；不按触点重复附加。已有单位直接透传，未定义的单位和标度后续补充。

若设备描述符分别声明 `x/y/z`，对应话题为 `state/force_x`、`state/force_y`、`state/force_z`，支持 `force_x_hz`、`force_y_hz`、`force_z_hz`（默认 0），也可统一使用 `force_hz`。三个字段共享一次完整触觉查询，取最高请求频率；SDK/ROS/Web 保留独立轴数值和传感器单位，不改名为 `fn/fd` 或合成 `xyz`。
