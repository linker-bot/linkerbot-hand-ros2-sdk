# 型号差异

各型号复用相同的 ROS 消息和客户端，端点由设备能力决定。首次使用请进入对应型号的功能文档。
所有型号使用[配套的 Hand 和 Transport 2.1.1 SDK](quick_start.md#原生-sdk-安装包)。

| 型号 | 关节数 | 总线 | 功能 |
| --- | ---: | --- | --- |
| [L6](l6.md) | 6 | Legacy CAN、HOP CAN / CAN FD、Modbus RTU | 角度、速度、力矩模式、控制增益、限位补偿、触觉 |
| [O6](o6.md) | 6 | Legacy CAN、HOP CAN / CAN FD、Modbus RTU | 角度、速度、加速度、触觉、Web 上位机 |
| [O6B](o6.md#o6b) | 6 | HOP CAN / CAN FD | 沿用 O6 HOP 关节顺序和触觉字段 |
| [L20Lite](l20lite.md) | 10 | CAN | 角度、速度、加速度、触觉点阵及合力/方向/接近值 |
| [L20](l20.md) | 16 | CAN、Modbus RTU | 角度、速度、触觉、故障清除 |
| [L30](l30.md) | 17 | CAN FD | 角度、速度、触觉、使能/失能、标定 |
| [O30](o30.md) | 20 | HOP CAN / CAN FD | 角度、速度、电流限制、关节受力停止参数、descriptor 触觉 |
| [A30](a30.md) | 21 | HOP CAN / CAN FD | 预览：位置、实时状态、限制参数、关节受力停止参数与 descriptor 触觉 |

## 能力与单位

- `HandCommandClient.joint_names` 给出关节顺序、raw 范围与 percent 端点。
- 驱动校验、`telemetry`、`operations` 决定命令、状态与管理服务。
- `firmware_unsupported_telemetry` 表示当前连接的固件拒绝了某些查询。
- raw 保留协议值；是否有物理单位由 `raw_unit`、`raw_scale_note` 和 `unit_confidence` 说明。

电流、速度与力矩的实时读数，分别不同于电流上限、配置速度与力矩限幅。

## 配置读取的三种结果

| read_mode | 含义 | 示例 |
| --- | --- | --- |
| `query` | 主动获取设备新样本 | O6 配置速度、O30 电流限制 |
| `command_response` | 最近一次有效的设备写回复 | L6 配置速度、O6 电流上限、L20Lite 配置 |
| `command_cache` | 本地成功下发的命令缓存 | L30 配置速度和电流上限 |

缓存读取保留原采集时间与序号，`success=true` 仍可能返回旧数据；请按采集时间和能力的过期阈值判断。恢复会使旧代次的缓存失效；没有数据时不会为了制造回读而自动发送写命令。

## L6

详见 [L6 功能文档](l6.md#型号差异与管理)。

## O6

详见 [O6 功能文档](o6.md#型号差异与管理)。

## L20Lite

详见 [L20Lite 功能文档](l20lite.md#型号差异与管理)。

## L20

详见 [L20 功能文档](l20.md#型号差异与管理)。

## L30

详见 [L30 功能文档](l30.md#型号差异与管理)。

## O30

详见 [O30 功能文档](o30.md#型号差异与管理)。

## A30

详见 [A30 预览版功能说明](a30.md)。

[返回总览](getting_started.md) · [English](../models.md)
