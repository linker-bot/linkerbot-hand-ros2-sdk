# Tactile data

The latest SDK `main` exposes named tactile fields through `HandForceField` on
`~/state/force_<field>`. ROS publishes SDK cache data; it does not add CAN queries.
Build messages and consumers with consistent `main` ROSIDL definitions.

| Field | Meaning | Legacy L6/O6, O20/L30 | L20Lite | O30 |
| --- | --- | --- | --- | --- |
| fn | Normal point/matrix raw values | Matrices | Matrices | Descriptor |
| fns | Normal resultant raw values | Unsupported | Five scalars | Descriptor |
| ft | Tangential point values | Unsupported | Unsupported | Descriptor |
| fts | Tangential resultant values | Unsupported | Five scalars | Descriptor |
| fd | Tangential point direction | Unsupported | Unsupported | Descriptor |
| fds | Tangential resultant direction | Unsupported | Five scalars | Descriptor |
| px | Proximity | Unsupported | Five scalars | Descriptor |
| xyz | Three-axis point values (axis-major in ROS raw) | Unsupported | Unsupported | Descriptor |
| xs/ys/zs | Axis resultants | Unsupported | Unsupported | Descriptor |
| t | Sensor temperature | Unsupported | Unsupported | Descriptor |

HOP L6/O6 follow their discovered sensor descriptors rather than the legacy column. The connected HOP O6 reports both fn (40 points per finger) and fns (one value per finger); do not assume fns is unavailable on every O6. Inspect the actual field topics instead of inferring support from the model name.

Installed sensor descriptors determine available fields. Web retrieves layouts internally; subscribe to the actual named field streams you need. There is no public capability directory or `force_field_capability()` inspection API.

## Values and layout

All `state/force_*` topics use `HandForceField`: `header, rows, cols, units, layout, fields, sensors`. Each sensor contains only `raw`. Invalid points are NaN, an empty raw array means the field is missing, and zero remains a valid reading.

The paired client and Web receive names, units, encoding and matrix dimensions through private integration metadata. Native descriptor segments preserve order; independent fields concatenate repeated semantics in that order. xyz has three components; Fn/Fd are not x/y aliases.

Independent L20Lite fn/fns acquisitions keep independent stamps. O30 fields from one physical query share acquisition identity. Scalar updates never restamp old matrices. Do not sum shared-field frequencies to estimate physical transactions.

## One numerical output

Duplicate state/tactile, state/tactile_sensors, state/normal_force_resultant and state/force outputs, plus six message types, are removed. Use force_fn/force_fns or the corresponding field. Without subscribers conversion is skipped; configured device polling is unchanged.

L20V10 HWK (firmware >=1.0.10) reports fn/fns through B1–B5 rows and device resultant trailers; B0 discovers the type. Older firmware retains matrix reads. Unverified TSSP_JZG/TSSP_HWK large-matrix response fragmentation remains unsupported.

<a id="o30-tashangather"></a>
TASHAN_GATHER fn/ft/fd/px are scalar fingertip values; no FnS is fabricated. YuanChu xyz/xs/ys/zs/t follow actual descriptors; visualization dimensions never reorder raw components. Acquisitions publish once. See [messages](messages.md).

## Polling

All tactile rates default to zero. For L20Lite, independently request matrices, normal resultants
and proximity:

```yaml
force_hz: 0.0
force_fn_hz: 20.0
force_fns_hz: 10.0
force_px_hz: 5.0
```

`force_ft_hz`, `force_fts_hz`, `force_fd_hz` and `force_fds_hz` follow the same rule.
Explicit positive rates for unsupported fields fail validation. Zero disables that field's request,
but a shared query can still return it.

`force_hz` automatically requests all supported descriptor-based tactile fields,
including YuanChu xyz/xs/ys/zs/t. Zero per-field rates do not exclude automatic fields.
Do not combine positive `force_hz` with positive fn/fns-specific rates; switch using
an atomic parameter update. Legacy streams retain their defaults: L20Lite performs
two independent fn/fns queries. O30 performs one descriptor transaction at the
maximum requested field rate.
For TASHAN_GATHER, fn=10, ft=20, fd=15, px=5 Hz requests one 20 Hz transaction, not 50 Hz.

`publish_rate_hz` controls idle cache checks; zero pauses ROS publication. While enabled,
SDK changes wake publication immediately. Diagnostics expose
`force_<field>_requested_hz/query_hz/achieved_hz` and `query_channel`.
Do not add shared-field sample rates to estimate bus traffic; use physical `channel_*` counters.

[Back to overview](getting_started.md) · [简体中文](zh/force.md)

## Query sensor information separately

```bash
ros2 service call /linkerbot_hand/get_sensor_info linkerbot_hand_msgs/srv/GetSensorInfo '{timeout_s: 1.0}'
```

The response contains success, sensors, error_code and message. Connection-generation checks remain internal; the response does not expose a connection counter.
Each sensor has a slot name, sensor_type (empty if unknown), rows/columns, flattened
row-major uint8 layout, and supported field names. Layout ones mean static physical
touchpoints, not current contact/validity. Unknown geometry is rows=columns=0 and
an empty layout. Information requests never call get_force; both paths share SDK
metadata caches, rediscovered on reconnect. A readable type with unverified data
framing has no advertised fields. Force values retain their original packed order.

Python: create a GetSensorInfo client, call_async(Request(timeout_s=1.0)), then check
success in its future callback. Reconstruct row r with
`list(sensor.layout[r * sensor.columns:(r + 1) * sensor.columns])`; zero rows means
unknown. Spin using the application's existing executor rather than blocking a
single-threaded callback.

XYZ publication follows verified SDK field support, including non-YuanChu sensors.
Known common layouts publish rows=3, cols=point count and axis-major raw
(`[x1..xN, y1..yN, z1..zN]`); layout retains the static physical occupancy mask.
Unknown or heterogeneous layouts still publish values and fields, with rows=cols=0
and layout empty. Geometry never decides whether a supported field is published.

Units come from the SDK: high-rate `HandForceField.units[i]` matches `sensors[i]`; low-rate sensor information uses `units[j]` for `fields[j]`. Unknown units are empty strings and never shift slots. No per-touchpoint units or new model scales are introduced.

Devices describing separate `x/y/z` axes publish `state/force_x`, `state/force_y` and `state/force_z`. Set `force_x_hz`, `force_y_hz`, `force_z_hz` (default 0), or use `force_hz`. These fields share one complete tactile query at the highest requested rate. SDK/ROS/Web preserve native axis values and sensor units without renaming them to `fn/fd` or fabricating an `xyz` field.
