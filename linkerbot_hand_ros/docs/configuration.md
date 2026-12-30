# Lifecycle and parameters

## Lifecycle

- configure validates parameters and constructs the device/ROS entities, without opening or querying hardware.
- activate opens, verifies identity, reads baseline and enables SDK polling/commands.
- deactivate stops commands and polling, retaining the connection without implicit motion/hold commands.
- cleanup/shutdown/error attempts bounded worker/device shutdown; failed cleanup retains resources for retry and reports errors.

Launch defaults to `autostart:=true`. Manual single-hand launch (`discover:=false`)
first checks that the ROS lifecycle state is unconfigured. Only this read may be
retried within the 30-second startup budget. Configure and activate are each sent
at most once. Without an explicit successful configure reply, launch never activates
the device, even if the state is now inactive. After a startup failure or cleanup,
a later configure leaves the driver inactive until you explicitly activate it.
For external management:

```bash
ros2 launch linkerbot_hand_ros hand.launch.py autostart:=false
```

In another configured terminal, perform the required transitions:

```bash
ros2 lifecycle set /linkerbot_hand configure
ros2 lifecycle set /linkerbot_hand activate
ros2 lifecycle set /linkerbot_hand deactivate
ros2 lifecycle set /linkerbot_hand cleanup
```

## Static parameters

Changes after configure require deactivate/cleanup first.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `model` | `l6` | Case-insensitive [SDK model](models.md); `l20-lite` also accepted |
| `side` | `left` in manual mode (empty for L30) | `left/right`; discovery has no default, see [A30](a30.md) |
| `protocol` | empty | SDK model default; [L30](l30.md) detects automatically when empty, explicit `legacy` selects Jingyi |
| `hop_transport` | empty | Manual HOP defaults to `can_fd`; explicit `can` or `can_fd`; discovery follows its recipe |
| `hop_request_id` | -1 | SDK default endpoint; manual A30 requires a known standard ID 0..0x3FE |
| `hop_brs` | false | Outgoing HOP FD BRS; invalid with classic CAN |
| `transport_json` | SocketCAN `can0` | Strict backend-specific JSON |
| `command_rate_hz` | 0 (auto) | SDK dispatch ceiling: 2000 Hz for O30 CAN FD, 250 Hz otherwise. Positive values override it at startup. This is not the polling rate. |
| `discrete_queue_capacity` | 16 | Bounded configuration/operation FIFO |
| `mailbox_capacity` | 256 | Device mailbox capacity |
| `route_queue_capacity` | 256 | Transport route queue capacity |
| `identity_timeout_s` | 0.2 | Each identity response stage, including follow-ups |
| `transaction_timeout_s` | 0.0 | Protocol defaults; positive values override ordinary response stages |
| `shutdown_timeout_s` | 2.0 | Worker/connection shutdown budget |
| `auto_reconnect` | false | SDK automatic safe recovery |
| `reconnect_initial_delay_s` | 0.1 | Initial reconnect backoff |
| `reconnect_max_delay_s` | 2.0 | Maximum reconnect backoff |
| `recovery_max_attempts` | 3 | Initialization attempts per recovery cycle |
| `recovery_timeout_s` | 5.0 | Execution budget per recovery cycle |
| `recovery_retry_delay_s` | 0.2 | Minimum receive-quiet interval before retry |

`model` uses SDK names; `product_code` retains reported product identity and is not a model argument.

### CAN handover and echo tests

For HOP devices that support `~/can_configuration`, finish pending commands and
stop the echo test before changing mode. The node drains readers and verifies
the identity and registers on the responding route before it resumes polling.
If a switch leaves the route unverified, run lifecycle `cleanup`, check the
device settings and configure again. A successful manual switch updates the
node's transport parameters, not the launch file. After changing a discovered
wire mode, rerun discovery instead of reconfiguring from the old candidate.
The device's BRS register is separate from the host's outgoing `hop_brs` flag.
Changing the register alone does not change host transmission. Classic CAN
always requires BRS off.

The `angle_echo_test` worker captures one valid measured pose per explicit start.
It waits for each acknowledgement or, on devices without a dedicated ACK,
new command feedback. At 50 ms intervals it checks the latest measured pose.
Deviation over 7/255 of an axis range stops the test (7 raw counts on O30).
Connection errors and existing fresh fault telemetry are checked at startup
and every 500 ms. No fault queries are added when fault polling is off.
Renewing a lease does not change the target.
The Web console pairs an explicit
start with an `angle_echo_renew` session identifier and renews only that active
session. A late renewal cannot restart a stopped test. Cancellation prevents
new submissions; already submitted commands may still complete.

## Runtime polling and publication

| Parameter | Default | Meaning |
| --- | --- | --- |
| `angles_hz` | 100 | Angle feedback target; policy selects queries/feedback |
| `angle_feedback` | `adaptive` | Query/command-feedback policy |
| `speeds_hz` | 0 | Measured speeds |
| `force_hz` | 0 | All supported descriptor-based tactile fields; legacy fn + fns |
| `force_fn_hz`, `force_fns_hz`, `force_ft_hz`, `force_fts_hz`, `force_fd_hz`, `force_fds_hz`, `force_px_hz` | 0 | Named tactile field requests |
| `temperature_hz`, `current_hz`, `faults_hz`, `voltage_hz` | 0 | Corresponding queried telemetry |
| `torques_hz` | 0 | Capability-declared torque channel; L6 is output/mode |
| `publish_rate_hz` | 100 | Idle cache checks; zero pauses state publication |
| `diagnostic_rate_hz` | 1 | Diagnostics publication |

Unsupported positive query rates fail validation. Zero stops that channel's query request,
without erasing cache or preventing command feedback. SDK cache changes trigger immediate publication;
Idle cache checks are capped at 100 Hz; fresh samples still wake publication immediately,
including when they arrive faster than 100 Hz. Early empty waits use an
interruptible delay. Each acquisition is published once per session. Connection
generations advance across verified mode changes even if the SDK instance is
replaced. Consumers derive staleness without replaying old data. Publication rate does not cap device polling.

`angle_feedback` accepts `query_only` (only query responses publish as angle state),
`command_feedback_only` (no supplementary queries; requires `returns_current_state=true`),
and `adaptive` (prefer feedback, query gaps). Query-only still retains command feedback in SDK cache/metrics.

```bash
ros2 param set /linkerbot_hand angles_hz 60.0
ros2 param set /linkerbot_hand angle_feedback query_only
ros2 param set /linkerbot_hand current_hz 10.0
```

Switch tactile shorthand/field rates atomically with
`AsyncParameterClient.set_parameters_atomically()` or `SetParametersAtomically`;
separate CLI calls are not one transaction. See [tactile polling](force.md#polling).

Updates apply after all ROS validation succeeds. Failed application restores the whole parameter/runtime
set; use the final response, as parameter events can show both proposal and restoration. Failed restoration
stops control and closes the connection: complete cleanup, configure and activate before resuming.
If the error path completed cleanup, configure/activate suffices. Nested parameter updates are rejected.
Lifecycle and parameter services share a mutually exclusive callback group; direct calls must also serialize.
The production process uses a multithreaded executor and a separate cache-change publisher.

## Timeouts and recovery

`identity_timeout_s` covers each identity response stage. ROS `transaction_timeout_s=0.0` maps to SDK
`None`; positive values override ordinary baseline/read/poll/response-requiring-command stages.
Timing starts after each request batch is sent and ends on a complete reply. Protocol pacing and write retries are unchanged.

Service `timeout_s` is a finite positive caller-wait budget with room for worker completion within
`shutdown_timeout_s`; it is not the response window and does not cancel shared recovery.

Recovery allows at most `recovery_max_attempts` initialization attempts within `recovery_timeout_s`.
Only identity/baseline response timeouts retry, not identity mismatches, protocol errors or writes.
The quiet interval is the maximum of configured delay, failed response window and protocol guard;
endpoint replies restart it within the same budget. Unsequenced protocols cannot detect arbitrarily late replies.
Blocking I/O is checked on return; expired recovery cannot commit readiness. Automatic reconnect can start another bounded cycle after backoff.

Recovery verifies identity, clears targets and reads baseline, without replaying commands, clearing faults,
enabling or calibrating. After generation changes, applications revalidate feedback and submit new targets.

## Transport JSON

See [connection examples](manual_connection.md). Every object requires `backend`; unknown keys, wrong types
and missing required fields fail validation.

| Backend | Required fields | Optional fields |
| --- | --- | --- |
| `socketcan` | `channel` | `nominal_bitrate`, `data_bitrate`, `auto_reconfigure`, `receive_own_messages` |
| `python_can` | `interface_name`, `interface_type` | `nominal_bitrate`; classic CAN only |
| `vendor_canfd` | None; indices default to 0 | `device_index`, `channel_index`, `library_path`, `nominal_bitrate`, `data_bitrate`, `config_flags`, `model`, `can_type`, `frame_type` |

Bitrates must match capability constraints; classic CAN rejects FD-only settings. SocketCAN booleans default
false. Vendor defaults are `config_flags=7`, `model=0`, `can_type=1`, `frame_type=4`; confirm adapter and
termination wiring. The vendor `model` field is not the hand model.

## Multi-device

Use one physical channel per hand. Namespaces isolate ROS names, not device frames.
The container configures every node before activating any; failure rolls back in reverse order and reports
cleanup errors. Independent launch processes do not provide group lifecycle management.

```yaml
/linkerbot_hand_container:
  ros__parameters:
    device_namespaces: [l6_left, o6_right]
    autostart: true

/l6_left/linkerbot_hand:
  ros__parameters:
    model: l6
    side: left
    transport_json: '{"backend":"socketcan","channel":"can0"}'
    angles_hz: 100.0

/o6_right/linkerbot_hand:
  ros__parameters:
    model: o6
    side: right
    transport_json: '{"backend":"socketcan","channel":"can1"}'
    angles_hz: 100.0
```

Save and launch:

```bash
ros2 launch linkerbot_hand_ros multi_hand.launch.py config:=/absolute/path/hands.yaml
```

`device_namespaces` must be nonempty/unique and have matching node parameter sections.
`autostart` defaults true; false allows individual lifecycle management. Separate channels use separate runtimes.
[Discovery deployments](discovery.md) add scanning and identity constraints using a different YAML schema.

[Back to overview](getting_started.md) · [简体中文](zh/configuration.md)

## On-demand output

`publish_joint_states` defaults to false; enable it at startup to publish raw `position` and the original acquisition timestamp, with empty name/velocity/effort. Its position unit is currently raw counts, not radians. publish_command_history defaults to false and can be enabled dynamically for diagnostic histories. Both are hand.launch.py arguments. See [messages](messages.md).

## Concise diagnostics

`diagnostics_verbose` defaults to false and can be changed at runtime. The default
contains communication health, active/paused/error channel rates, timeouts and
fault summaries with abnormal joints only. The Web console also shows cumulative
sent and received frame and byte counts by default. These counters come from
the SDK cache, cover the entire shared transport channel and require no extra
device queries. Set the parameter to true for queue depths, command counters
and sample ages. Current ROS operation failures affect status;
historical totals do not keep a recovered device in warning. Fault acquisition
timestamps remain available in both modes; connection and sample counters are
only exposed in verbose diagnostics. Unknown bus-error
counts remain none. Web displays the supplied diagnostics; the benchmark explicitly
enables full counters.
