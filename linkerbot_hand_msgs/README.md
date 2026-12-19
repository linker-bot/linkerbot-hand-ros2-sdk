# linkerbot_hand_msgs

Version 3.0 ROSIDL interfaces. Build messages, driver, Web and downstream nodes together.

Angles, measured speeds, currents and temperatures use header/unit/raw. The header retains original acquisition time. Unchanged telemetry messages retain raw/meta, including sequence and connection generation. Device identity contains neither a header nor sample metadata. Private integration metadata retains only the control bounds, joint order and tactile layouts used by the paired driver/client/Web. Device identity is published through device_info. The public capabilities topic and full capability message tree are removed. Named force_<field> streams are the sole tactile outputs; duplicate matrix/descriptor/resultant output types are removed. GetSensorInfo returns static sensor type, occupancy layout and supported fields separately from live values.

Fault summaries use diagnostic_msgs/DiagnosticArray on /diagnostics. O30 HOP 0.0.4 also publishes all decoded joint faults on `state/faults` (`HandFaultState` with `HandJointFault[]`). Use `SubmitCommand` for `clear_faults` or `ForceSetAngles` to send a single angle target after the clear response. Command statuses retain summary progress; full transitions are opt-in via publish_command_history. Unsupported physical-radian conversions are rejected, never zero-filled.

See [message fields and migration](../linkerbot_hand_ros/docs/messages.md) / [中文迁移说明](../linkerbot_hand_ros/docs/zh/messages.md) and [ROS API](../linkerbot_hand_ros/docs/ros_api.md). Source [msg](msg) and [srv](srv) definitions are authoritative.
