# Model differences

Models share the same ROS messages and client; endpoints follow device capabilities. Start with the feature guide for your model.
All models use the [paired Hand and Transport 2.1.1 SDKs](quick_start.md#native-sdk-wheels).

| Model | Joints | Bus | Features |
| --- | ---: | --- | --- |
| [L6](l6.md) | 6 | Legacy CAN, HOP CAN / CAN FD, Modbus RTU | Angles, speeds, torque mode, gains, limit compensation, tactile data |
| [O6](o6.md) | 6 | Legacy CAN, HOP CAN / CAN FD, Modbus RTU | Angles, speeds, accelerations, tactile data, Web console |
| [O6B](o6.md#o6b) | 6 | HOP CAN / CAN FD | O6 HOP joint order and tactile fields |
| [L20Lite](l20lite.md) | 10 | CAN | Angles, speeds, accelerations, matrices and resultant/direction/proximity fields |
| [L20](l20.md) | 16 | CAN, Modbus RTU | Angles, speeds, tactile data, fault clearing |
| [L30](l30.md) | 17 | CAN FD | Angles, speeds, tactile data, enable/disable, calibration |
| [O30](o30.md) | 20 | HOP CAN / CAN FD | Angles, speeds, current limits, stall detection time, descriptor tactile data |
| [A30](a30.md) | 21 | HOP CAN / CAN FD | Preview: position, live state, limits, stall settings and descriptor tactile data |

## Capabilities and units

- `HandCommandClient.joint_names` defines joint order, raw ranges and percent endpoints.
- driver validation, `telemetry` and `operations` define commands, state and management services.
- `firmware_unsupported_telemetry` identifies queries rejected by firmware in the current connection.
- Raw values retain protocol data. Check `raw_unit`, `raw_scale_note` and `unit_confidence` for physical-unit information.

Live current, speed and torque differ from current limits, configured speeds and torque limits.

## Three configuration read modes

| read_mode | Meaning | Examples |
| --- | --- | --- |
| `query` | Request a fresh device sample | O6 configured speeds, O30 current limits |
| `command_response` | Last valid device write reply | L6 configured speeds, O6 current limits, L20Lite settings |
| `command_cache` | Locally dispatched command cache | L30 configured speeds and current limits |

Cache reads preserve original acquisition time and sequence; `success=true` can still return old data; compare its collection time with the application freshness threshold. Recovery invalidates old-generation caches. Missing samples never cause an automatic write to manufacture readback.

## L6

See [L6 feature guide](l6.md#model-details-and-management).

## O6

See [O6 feature guide](o6.md#model-details-and-management).

## L20Lite

See [L20Lite feature guide](l20lite.md#model-details-and-management).

## L20

See [L20 feature guide](l20.md#model-details-and-management).

## L30

See [L30 feature guide](l30.md#model-details-and-management).

## O30

See [O30 feature guide](o30.md#model-details-and-management).

## A30

See the [A30 preview guide](a30.md).

[Back to overview](getting_started.md) · [简体中文](zh/models.md)
