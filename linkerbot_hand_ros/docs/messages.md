# Message fields

Use the [matching SDK package](quick_start.md) for `SampleTimestamp`, raw/meta, clock injection and RS485 discovery. The [CI dependency list](../../.github/ci-dependencies.json) records the exact Transport and Hand revisions used for compatibility tests.

Version 3.0 changes the ROSIDL ABI. Stop old nodes and rebuild messages, driver, Web and downstream consumers together in a fresh workspace. Do not overlay old installed interfaces.

## Default state

`GetSensorInfo` responses now contain `success`, `sensors`, `error_code` and `message`; `connection_generation` is removed. Rebuild the message package, driver, Web and generated service clients together. The driver still rejects sensor-information reads that cross a connection change.

Angles (`HandJointState`) and measured speed, current, torque, temperature and voltage (`HandStateTelemetry`) use `header`, `unit`, `raw`, in that order. `unit` is a string copied from the SDK sample; an empty string means unknown. Readings are not rescaled. `HandDeviceInfo` on the topic and in `get_device_info.info` has neither `meta` nor `header`.

Public sample messages do not carry sequence or connection generation. `HandTelemetry` and `SampleMetadata` are removed; rebuild subscribers to torque/voltage with `HandStateTelemetry`. Per-channel counters and connection isolation remain internal. Simulation time zero is valid. `HandStallProtectionState` contains `header`, `detection_times[]`, `thresholds[]`, `hold_currents[]` and one corresponding `*_unit` string per array; its stamp is the oldest acquisition among the included settings, and unsupported thresholds are empty. Management services keep their existing flat arrays and headers.

Collection time is copied from the SDK's sec/nanosec acquisition stamp. On built-in transports the paired Hand 2.1.0 SDK maps C++ reception time onto the ROS clock. Pausing `/clock` holds the acquisition timestamp (including zero); polling and timeouts remain monotonic. Switching `use_sim_time` or rewinding the clock cancels angle echo and suppresses old cached samples until new acquisitions arrive. The driver keeps the last 1,024 clock updates. A delayed sample with no remaining clock evidence is unavailable, never stamped with its publication time.

Configure Web with the same `use_sim_time` as its drivers; synchronize clocks across hosts. Use the channel's stale_after_s and collection time for freshness, and reset application state when reconnecting. Public stamped messages alone cannot identify every delayed sample from a previous connection.

## Device identity and internal layout

Device identity is published once through `~/device_info`, without a duplicate capability tree. Missing strings are empty; versions retain `text`. Necessary numeric presence markers remain.

The public `~/capabilities` topic and `HandCapabilities` are removed. The paired `HandCommandClient` and Web automatically consume compact private metadata for actual control bounds, joint order, tactile layouts and connection isolation. This integration topic is still visible in the ROS graph; it is not a user capability directory. Use `client.model`, `client.joint_names` and `client.is_ready()`; read serial numbers and versions from `device_info`. Existing capability subscribers must migrate and rebuild with the matching message package.

Angle messages no longer repeat joint names or derived arrays/masks. SDK callers can explicitly use `get_angles(timeout=..., formats=("percent",))`; raw remains available. Missing mappings reject the request before I/O. ROS clients can reuse SDK conversion functions and the model conversion mappings. Web computes percentages for display. Optional `publish_joint_states:=true` publishes `sensor_msgs/msg/JointState` on `~/joint_states`. For now, `position` contains the unchanged raw counts (0–255 on these models), not radians. `header.stamp` is the angle acquisition timestamp, identical to `~/state/angles.header.stamp`; `name`, `velocity` and `effort` are empty. Array order follows the model joint order. This raw view is not suitable for consumers expecting physical joint positions.

`~/get_angles` (`linkerbot_hand_msgs/srv/GetRawValues`) reads measured angles once using `timeout_s`. A successful response includes the acquisition stamp, unit and `raw` in joint order. It also works at `angles_hz=0` and does not change polling. For configured targets, use `~/get_configured_angles` where supported.

## Tactile and faults

All `state/force_*` topics use `HandForceField`: `header, rows, cols, units, layout, fields, sensors`. Each sensor contains only `raw`. Invalid points are NaN, an empty raw array means the field is missing, and zero remains a valid reading.

The duplicate tactile/tactile_sensors/normal_force_resultant/state/force outputs and their six custom message types are removed. Subscribe to force_fn/force_fns or the corresponding named field. Static sensor type, occupancy and supported fields come from get_sensor_info; Web uses the same source. Independent scalar updates retain old matrix timestamps. FnS is never manufactured by summing Fn. See [tactile data](force.md).

O30 HOP 0.0.4 publishes `HandFaultState` on `~/state/faults` (best effort, depth 1, once per acquisition). The header carries the acquisition time. Each `HandJointFault` in `joints[]` contains `joint_name`, decoded `codes[]` and corresponding Chinese `descriptions[]`, without raw bytes. Both lists are empty for a joint reporting no faults.

Standard `/diagnostics` retains the `<driver full name>: faults` summary. Missing or stale acquisitions produce STALE; unknown faults remain faults. Both outputs share the SDK cache without extra device I/O. `faults_hz` controls acquisition and `diagnostic_rate_hz` controls diagnostics. Setting `publish_rate_hz=0` pauses state publication but not diagnostics.

## Command summaries

Correlation IDs, stage, sent_frames and errors remain. transitions is empty by default; explicitly set `publish_command_history=true` to include diagnostic history. The benchmark enables this option. Acceptance, dispatch and ACK do not prove mechanical arrival.

[Back to overview](getting_started.md) · [简体中文](zh/messages.md)

## Configuration endpoints

Nine configuration state topics are removed; use their existing `GetRawValues`
services. Six configuration command topics and corresponding `HandCommandClient`
publishing methods are replaced by `SetRawValues` services. Real-time raw and tactile
message layouts do not change. See [API migration](ros_api.md#configuration-migration).
The retained `state/stall_protection` is a configuration snapshot, not a fault event;
it uses reliable transient-local depth-one QoS for late subscribers. Check its
original acquisition time and connection generation before treating it as current.

Source the ROS underlay, rebuild the message package, driver, GUI and affected consumers together, then source the matching install overlay. Roll back all those components together; mixed schemas are not supported on changed interfaces. Stamped samples carry acquisition time, not sequence or connection generation, so not all delayed samples from a previous connection can be identified.

`ForceSensorValue` no longer contains `online`; only `raw` remains. Rebuild the
message package, driver, Web GUI and downstream subscribers against the same
message version. Query failures retain the existing error and diagnostic paths;
this change does not introduce partial query results.

## SDK unit passthrough

Numeric state `unit` is copied from the SDK; `GetRawValues` responses also return it. Stall snapshots and `GetStallProtection` responses carry `detection_times_unit`, `thresholds_unit` and `hold_currents_unit`.

High-rate `HandForceField.units[i]` corresponds to `sensors[i]`, beside `rows/cols`. Low-rate sensor information uses `units[j]` for `fields[j]`. Unknown entries remain empty strings without shifting slots. ROS and Web do not infer physical units.

This change connects the fields using existing SDK metadata only; model units and scales will be completed later. The uint8-to-string change and added message/service fields require rebuilding messages, driver, Web and downstream nodes together.
