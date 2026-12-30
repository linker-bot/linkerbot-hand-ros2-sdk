# ROS 2 API Reference

The driver exposes the Hand SDK contract through typed interfaces. Topic
arrays follow the model joint order or `HandCommandClient.joint_names`; there is no
ROS model table.

## Lifecycle

| Transition | Device behavior |
| --- | --- |
| configure | Construct one `HandDevice`; zero transport open and zero device I/O |
| activate | Open, verify identity/firmware, start SDK polling, enable commands |
| deactivate | Remove command subscriptions and stop SDK polling; keep connection |
| cleanup/shutdown | Bounded `close()` and ROS entity destruction |

## Parameters

Defaults, live update behavior, timeouts and recovery are specified in
[Lifecycle and parameters](configuration.md). Tactile polling uses `force_hz` or
`force_<field>_hz`; [tactile fields](force.md) explains shared queries.

## Multi-Device Process

Use [discovery](discovery.md) or [manual multi-hand YAML](configuration.md#multi-device).
Each hand has its own namespace and physical channel. Group startup configures every node
before activation; failures trigger reverse-order cleanup. ROS namespaces do not isolate device traffic.

## Command Topics

| Topic | Type | Meaning |
| --- | --- | --- |
| `~/command/angles` | `linkerbot_hand_msgs/msg/HandJointCommand` | Percent or protocol-raw angle target |
| `~/command/speeds` | `linkerbot_hand_msgs/msg/HandRawCommand` | Protocol-raw configured speed |
| `~/command/current_limits` | `linkerbot_hand_msgs/msg/HandRawCommand` | Protocol-raw current limit |
| `~/command/torques_limits` | `linkerbot_hand_msgs/msg/HandRawCommand` | Raw torque limits on supported models |
| `~/command/torques` | `linkerbot_hand_msgs/msg/HandRawCommand` | Protocol-supported raw torque/output; meaning depends on the model, not uniformly calibrated N·m |
| `~/command/status` | `linkerbot_hand_msgs/msg/HandCommandStatusBatch` | Bounded batch of changed SDK command histories |

Continuous command topics use best-effort, depth-one QoS. The active driver subscribes only to supported commands. `ACCEPTED` means admitted to the SDK;
`DISPATCHED` means transport send succeeded; `ACKNOWLEDGED` requires an explicit
device-protocol ACK. None of these means mechanical arrival.

Each command carries a non-zero `client_id`, a client-local `user_sequence`,
and `publisher_stamp`. Every `HandCommandStatusBatch.statuses[]` entry echoes
that composite key and adds `driver_received_stamp`. `transitions[]` is empty by default;
`publish_command_history=true` enables full SDK history, and the benchmark enables it automatically.
Clients must iterate every entry and match both ID fields;
a final `ACKNOWLEDGED` status does not replace the explicit `DISPATCHED`
transition when measuring actual sends.

### L6 torque output/mode

`HandCommandClient.set_torques(values)` publishes six integer raw values in
capability joint order on `~/command/torques`. L6 opcode `0x03` accepts `0..255`:
zero selects position mode for that joint; `1..255` selects torque mode and its
output. These are protocol counts, not calibrated N·m or current limits.

Once admitted, these commands share the SDK's bounded configuration/operation
FIFO: a zero returning a joint to position mode must not be replaced by a later
torque target. The ROS topic still uses best-effort depth-one QoS, so the FIFO
does not guarantee admission of every DDS publication. Observe command status
for accepted commands. The SDK guards mode changes with a 20 ms pre-dispatch
delay and a post-dispatch delay of 150 ms if any value is zero, otherwise 20 ms;
ROS does not implement a second timing loop.

A valid write reply can contain the previous output/mode values. ACK confirms
the exchange, not equality with the target. `~/state/torques` retains the actual
reply, and `torques_hz` controls fresh SDK polling. The SDK's `get_torques()` can
also query a fresh sample; no ROS `~/get_torques` service is exposed. L6 samples
use header/unit/raw. Raw value semantics are documented in the model protocol guide. The output/mode readback
is not measured physical torque. Current limits (`0x02`) and live current
(`0x36`) remain separate channels.

## State Topics

| Topic | Type | Meaning |
| --- | --- | --- |
| `~/device_info` | `HandDeviceInfo` | Cached verified identity and version fields |
| `~/state/angles` | `HandJointState` | Raw values and acquisition metadata |
| `~/joint_states` | `sensor_msgs/msg/JointState` | Optional raw position and acquisition timestamp; name/velocity/effort empty. Enabled with `publish_joint_states:=true`; position is not radians |
| `~/state/measured_speeds`, `currents`, `torques`, `temperatures`, `voltages` | `HandStateTelemetry` | `header`, `unit`, `raw` |
| `~/state/stall_protection` | `HandStallProtectionState` | Flat raw stall settings with their oldest acquisition timestamp |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Zero-I/O SDK health and transport metrics |

Tactile fields use `HandForceField` on `~/state/force_fn`, `force_fns`, `force_ft`,
All `state/force_*` topics use `HandForceField`: `header, rows, cols, units, layout, fields, sensors`. Each sensor contains only `raw`. Invalid points are NaN, an empty raw array means the field is missing, and zero remains a valid reading.

<a id="o30-tashan_gather-scalar-fields"></a>
O30 TASHAN_GATHER exposes fn/ft/fd/px per-finger scalars; see the
[layout and validity rules](force.md#o30-tashangather).

Device info includes adapter/control/bootloader versions,
protocol name/version, supply range, MCU UID, build time, supported interfaces and
reported side. Missing strings are empty, and version fields retain only `text`;
reported side is distinct from the configured/resolved side.

`<semantic>` is one of `measured_speeds`, `currents`, `torques`,
`temperatures` or `voltages`, depending on the model. Configured speeds,
accelerations, current/torque limits, motion times, limit compensation and gains
are read only through their `get_*` services; they have no `state/*` topics.
A state message is published only when its SDK connection generation or
acquisition sequence changes.

An explicit firmware rejection remains an unsupported-operation error. Repeated communication failures only pause that polling channel; active reads or reapplying rates allow retry. Timeouts do not establish device support.

Stamped state carries acquisition time and raw readings. Sequence and connection generation stay internal. Model documents and private paired-client metadata describe names, units and layouts. See the [message migration reference](messages.md).

Standard `/diagnostics` retains the `<driver full name>: faults` summary and stale status. O30 HOP 0.0.4 also publishes decoded identifiers and Chinese descriptions for all 20 joints on `~/state/faults` (`HandFaultState`), including joints with no reported fault. Set `faults_hz > 0` for periodic reads; see [O30 examples](o30.md#whole-hand-faults-clearing-and-motion).

## Services

| Service | Type | Result semantics |
| --- | --- | --- |
| `~/get_sensor_info` | `GetSensorInfo` | Static sensor type, occupancy and fields; reuse the session cache |
| `~/can_configuration` | `ConfigureCAN` | Read, switch mode/BRS, or explicitly save communication configuration |
| `~/set_accelerations`, `~/set_motion_times` | `SetRawValues` | Asynchronous configuration admission; final result on command status |
| `~/get_device_info` | `GetDeviceInfo` | Admin worker performs one fresh identity transaction |
| `~/get_stall_protection` | `GetStallProtection` | Reads the supported stall settings; O30 returns all three with a matching SDK |
| `~/get_stall_detection_times` | `GetRawValues` | Raw stall detection times |
| `~/get_stall_thresholds` | `GetRawValues` | Raw stall thresholds |
| `~/get_stall_hold_torques` | `GetRawValues` | L6 RS485: raw stall hold current under the historical service name |
| `~/get_configured_speeds` | `GetRawValues` | Configured speeds; device query, write response or command cache according to capability |
| `~/get_configured_accelerations` | `GetRawValues` | Configured accelerations |
| `~/get_current_limits` | `GetRawValues` | Current limits; device query, write-response cache or command cache according to capability; absent on L20 |
| `~/get_torques_limits` | `GetRawValues` | Configured torque limits on supported models |
| `~/get_motion_times` | `GetRawValues` | Motion-time configuration |
| `~/set_stall_detection_times` | `SetRawValues` | Asynchronous raw configuration acceptance |
| `~/set_stall_thresholds` | `SetRawValues` | Asynchronous raw configuration acceptance |
| `~/set_stall_hold_currents` or `~/set_stall_hold_torques` | `SetRawValues` | Asynchronous raw hold current setting; L6 RS485 uses the latter |
| `~/get_limit_compensations` | `GetRawValues` | Fresh raw limit configuration |
| `~/set_limit_compensations` | `SetRawValues` | Asynchronous FIFO admission; reports queue-full rejection |
| `~/get_position_kp`, `~/get_position_kd`, `~/get_torque_kd` | `GetRawValues` | Fresh L6 raw gain values |
| `~/set_position_kp`, `~/set_position_kd`, `~/set_torque_kd` | `SetRawValues` | L6 gain FIFO admission; protocol completion is reported asynchronously |
| `~/save_parameters` | `SubmitCommand` | Capability-gated non-volatile save; observe command status for protocol ACK |
| `~/clear_faults` | `SubmitCommand` | Asynchronous discrete command acceptance |
| `~/force_set_angles` | `ForceSetAngles` | O30 HOP 0.0.4: one command ID covers a clear and one angle write after its ACK, without a recheck or retry |
| `~/enable`, `~/disable`, `~/calibrate` | `SubmitCommand` | Capability-gated asynchronous acceptance |
| `~/recover` | `Recover` | Bounded identity-verified safe recovery |

Services are created according to command, telemetry or operation capabilities and require an
active driver. `SetRawValues`/`SubmitCommand` responses report admission through `accepted`;
follow the returned `command_id` in command status (`client_id=0` for service commands).
Topic commands use `(client_id, user_sequence)`; rejection before SDK admission can appear
only in diagnostics without a command handle. Use setter services when admission feedback is required.

Active reads run in one separate bounded admin worker. Control callbacks and
state publishers never wait for these transactions. Services return stable
`error_code` fields; clients must not parse error text.

Detailed diagnostics (`diagnostics_verbose=true`) expose each channel's requested and achieved rate, completed read
transactions, command-feedback samples, policy-counted feedback samples,
feedback policy, deadlines, timeouts, and cached data age. These counters let
benchmarks distinguish active angle queries from verified command feedback.

Examples: [commands and Python](examples.md).

## L6 Control Gains

`position_kp`, `position_kd` and `torque_kd` provide reliable setter and query
services only. See [L6 model features](models.md#l6) for
ranges and raw semantics. Setters report FIFO admission, not protocol completion;
there is no gain polling parameter or implicit mode change/save.

## On-Demand Raw Reads

`GetRawValues` endpoints are created during configure from telemetry capabilities and called
while active. Command support alone does not imply a readable channel. Service queries update
SDK caches and return the sample in the response, without a duplicate configuration state topic; subscribing to a topic does not query the device,
enable polling or send configuration writes.

| `read_mode` | Behavior | Examples |
| --- | --- | --- |
| `query` | Request a fresh post-call device sample | O6 configured speeds/accelerations, O30 current limits |
| `command_response` | Read the last valid device write reply without I/O | L6 configured speeds, O6 current limits, L20Lite settings |
| `command_cache` | Read the local command cache, not live device feedback | L30-J configured speeds/current limits after dispatch; L30-Z configured speeds/torques after acknowledgement |

Check `success`, then read the top-level `raw` array. `header.stamp` is the original
sample acquisition time, including for cache reads. `GetStallProtection` returns
top-level `detection_times`, `thresholds` and `hold_currents` arrays; its timestamp is
that of the oldest included sample. Unsupported `thresholds` is empty and does not
contribute to the timestamp. `frame_id` is empty; failed responses have a zero timestamp. The response `message` describes
whether I/O occurred; use `error_code` for error handling. No physical-unit conversion
is performed.

Current and torque interfaces remain independent:

- Live current uses `current_hz` and `state/currents`; it does not populate or replace current limits.
- O6 `get_current_limits` retains complete write replies, whose values may differ from the target.
  These are write-response cache reads, not measured current or active limit queries.
  A later failed write in the same generation leaves the previous valid reply readable, without
  confirming the failed target. Recovery invalidates it until another complete write reply.
- L20 has no limit readback. L20Lite speed/current-limit commands require both valid write replies
  for ACK; their configuration caches are independent of measured speed/current.
- O30 supports current limits (`0x04`).
  Torque, torque limits, acceleration, joint voltage and motion time endpoints are absent for O30. Positive `torques_hz` and `voltage_hz` requests are rejected.
- L6 `command/torques` selects output/mode as described above.

See [model features](models.md) for each model's supported settings and operations.
L20Lite stall protection has three setters and a reliable transient-local
`state/stall_protection` configuration snapshot for late subscribers, but no
`get_stall_protection`; `hold_currents` is the common post-stall current field.

| Failure | Result |
| --- | --- |
| No valid command-derived sample | `unsupported_operation`, invalid state; no write is sent to manufacture a sample |
| Optional query disabled for this firmware | `unsupported_firmware`; declared endpoint remains |
| Inactive or closing | `device_not_ready` |
| Invalid timeout | `validation` |
| SDK timeout/protocol failure | Original stable SDK error code |

`timeout_s` must be finite and positive, with worker shutdown margin fitting inside
`shutdown_timeout_s`. Queries share device/bus scheduling with commands; use them on demand.

## L6 Limit Compensation

`limit_compensations` uses six 0..255 raw counts, with unknown physical scale/direction.
Use the reliable `set_limit_compensations` service;
`get_limit_compensations` performs an active query and returns configuration, not measured angles.
There is no compensation command topic or configuration state topic.
An exact six-byte echo is required for ACK; no implicit save is performed.
See [L6 features](models.md#l6) and [service semantics](#services).

## QoS and publication

| Interface | Reliability | Durability | Depth |
| --- | --- | --- | --- |
| Commands and state | Best effort | Volatile | 1 |
| Command status | Reliable | Volatile | 32 |
| Identity, private description and stall configuration snapshot | Reliable | Transient local | 1 |

Use compatible subscription QoS (for CLI state reads, `--qos-reliability best_effort`
can make the choice explicit). `~/` is relative to the driver node, normally `/linkerbot_hand`.
Each acquisition sequence is emitted once per connection generation. Consumers and diagnostics
calculate age/staleness; aging a cached sample does not republish it. Disabled polling does not erase existing cache
or prevent command feedback. `publish_rate_hz=0` pauses ROS state publication.

SDK cache changes wake a dedicated publisher; the production ROS process uses a
`MultiThreadedExecutor`. The private description is refreshed from SDK memory, without device queries.
For control-loop readiness, status correlation and waiting rules, use
[application integration](business_integration.md) and [client waits](client_waits.md).

[Back to overview](getting_started.md) · [简体中文](zh/ros_api.md)

Polling channels expose `channel_<name>_paused`. Three consecutive automatic
read failures pause only that channel, preserving its requested rate and original
error. A successful explicit read or reapplying the same polling plan resumes it.
Web diagnostics show the pause; applying query frequencies again retries it.
`transport_bus_errors` uses the Transport cache of the kernel interface counter,
refreshed about once per second on SocketCAN. It may reset with the interface.
MiniCANFD and backends without an equivalent source report `none`; Web displays
an unavailable metric rather than zero. Unknown software errors use `internal`
and retain their cause.

`~/get_sensor_info` (`GetSensorInfo`) returns cached static sensor type, occupancy and fields without live force acquisition; see [force](force.md). `diagnostics_verbose=false` selects concise diagnostics; full counters require true.

## Configuration migration

Configuration setters use services exclusively. `accelerations`, `motion_times`,
`limit_compensations`, `position_kp`, `position_kd` and `torque_kd` no longer have
`command/*` topics or publishing methods on `HandCommandClient`. Use the corresponding
`set_*` service (`SetRawValues`). This is an intentional client API change; a service
response is not a `CommandPublication` and must not be passed to the client's
`wait_for_terminal_status(user_sequence)`.

The nine configuration `state/*` topics are removed. Read their values through
`get_configured_speeds`, `get_configured_accelerations`, `get_current_limits`,
`get_torques_limits`, `get_motion_times`, `get_limit_compensations`,
`get_position_kp`, `get_position_kd` and `get_torque_kd`. Only supported services exist.
Raw angle control, measured telemetry and tactile subscriptions are unchanged.

Subscribe to `command/status` before submitting a service command and retain bounded
recent statuses so a fast completion arriving before the service response is not lost.
Match the returned `command_id`, with `client_id=0`; `accepted` is admission only.
Configuration writes do not implicitly save Flash. See [client waits](client_waits.md).

Configuration setters and discrete command services share the mutually exclusive
lifecycle callback group: submission and status registration finish before
deactivation can begin. New requests while inactive return `device_not_ready`.
This orders ROS admission; it does not imply device execution or mechanical
completion. Blocking reads and recovery retain a separate callback group.

## SDK unit passthrough

Numeric state `unit` is copied from the SDK; `GetRawValues` responses also return it. Stall snapshots and `GetStallProtection` responses carry `detection_times_unit`, `thresholds_unit` and `hold_currents_unit`.

High-rate `HandForceField.units[i]` corresponds to `sensors[i]`, beside `rows/cols`. Low-rate sensor information uses `units[j]` for `fields[j]`. Unknown entries remain empty strings without shifting slots. ROS and Web do not infer physical units.

This change connects the fields using existing SDK metadata only; model units and scales will be completed later. The uint8-to-string change and added message/service fields require rebuilding messages, driver, Web and downstream nodes together.
