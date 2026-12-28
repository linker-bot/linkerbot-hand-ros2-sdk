# Automatic discovery and reusable deployment

Use manual launch, ROS parameter YAML or automatic discovery. Discovery reads
identity through the source Hand SDK, closes probes, then constructs each driver
through its candidate factory. It does not change host CAN settings or send extra
motion, enable, fault-clear or calibration commands. Use one hand per channel.

## Three startup modes

```bash
# Manual single hand
ros2 launch linkerbot_hand_ros hand.launch.py \
  model:=l6 side:=left \
  transport_json:='{"backend":"socketcan","channel":"can0"}'

# Exactly one unique verified hand, keeping /linkerbot_hand
ros2 launch linkerbot_hand_ros hand.launch.py discover:=true

# Discover all verified hands in scope, save the deployment, then activate the group
ros2 launch linkerbot_hand_ros multi_hand.launch.py discover:=true
```

By default, single-hand zero/multiple/incomplete candidates fail without choosing the first
hand. Multiple candidates produce a list and copyable commands to limit scope:

```bash
ros2 launch linkerbot_hand_ros hand.launch.py discover:=true channels:=can0
```

`channels` is a comma-separated list of SDK report names: `can0`,
`pcan:PCAN_USBBUS1`, `slcan:COM5`, `minicanfd:0:0`. Missing interfaces do not
trigger fallback. Discovery cannot mix explicit `model` or `transport_json`;
single-hand runtime arguments (e.g. `angles_hz:=50`) and `namespace` still apply.
Single-hand discovery follows ROS namespace rules: relative paths are under the
enclosing `PushRosNamespace`, while absolute paths stay fixed.

If the only candidate is a recognized HOP hand such as [A30](a30.md) reporting only `missing_side`, supply its
actual side, e.g. `ros2 launch linkerbot_hand_ros hand.launch.py discover:=true channels:=can1 side:=right`.
There is no default side in discovery. An explicit side cannot override the device,
select among candidates, or resolve other identity errors. Multi-hand scans still
skip partial candidates. A saved deployment can supply the side via `match.side`
for that hand; every other recorded match property must agree, including any
`reported_side`. A user-supplied side is never recorded as device-reported.

With no explicit `backends`, `channels:=can0` enumerates only SocketCAN and does
not load the MiniCANFD library. An unrestricted scan continues using verified
hands on other backends; an unused optional MiniCANFD library failure is only
logged at DEBUG after a verified hand is found. If no verified candidate is found
(including partial identities), a short message says that MiniCANFD was skipped.
Explicit MiniCANFD selection, configuration or a saved MiniCANFD binding keeps
a short library error and a suggested check in normal logs; full diagnostics
are retained at DEBUG. Use `log_level:=debug` with either launch entry point.

Multi-hand discovery needs at least one verified candidate. It shows interface,
model, physical side, backend, then assigned namespace. Illustrative output:

```text
can0: L6, left, socketcan, can [verified]
can1: O6, right, socketcan, can_fd [verified]
binding namespace=/l6l -> can0 (L6)
binding namespace=/o6r -> can1 (O6)
configuration saved: /working/directory/hands.yaml
```

Partial identities and backend failures remain visible. Multiple responding
endpoints on a selected channel, duplicate bindings or unresolved probe cleanup
block startup. Any selected node activation failure rolls back the group.
Discovery startup failures return a nonzero launch exit status for scripts.

## Rescan or reuse fixed roles

```bash
ros2 launch linkerbot_hand_ros multi_hand.launch.py \
  discover:=true channels:=can0,can1 output:=./hands-lab.yaml

# Deactivate, clean up and exit first. Use the path printed by discovery.
ros2 launch linkerbot_hand_ros multi_hand.launch.py config:=./hands-lab.yaml
```

`discover:=true` rescans on each launch, even when `output` already exists.
The same rules apply to the default `./hands.yaml` and any explicit path:

| Output before discovery | Result |
|---|---|
| Missing | Create the file atomically. |
| Valid deployment, same settings and bindings | Reuse it without rewriting. |
| Valid deployment, different settings or bindings | Back up the original contents to `hands.yaml.bak` (then `hands.yaml.bak.1`, etc.) before atomically replacing the deployment. |
| Other regular file | Keep it intact. Save to `hands.generated.yaml`, then `hands.generated-1.yaml`, etc., reusing a matching deployment if available. |

The log shows the actual absolute path and a `config:=` command to copy.
Use that command to keep edited roles and parameters: it reads the deployment
without updating it. Discovery rejects directories and symbolic links as output
and protects files created or changed during the scan. A save failure prevents
activation. If activation fails afterwards, the saved file remains available.

`config` accepts ROS parameter files and generated discovery deployments.
Discovery deployments use `schema: linkerbot_hand_ros.discovery`, `version: 1`, `autostart`,
`discovery` settings and a `hands` list of `namespace`, `match`, `parameters`.
Unknown versions/keys, duplicate keys/namespaces/channels fail validation.
These deployments must be loaded through launch, not ROS `--params-file`.

SDK aliases provide initial namespaces such as `/l6l`. Edit the saved namespace
for a business role. Multi-hand discovery puts aliases under the container
namespace: `PushRosNamespace("/robot")` produces `/robot/l6l` and `/robot/o6r`.
These absolute paths are saved once; loading under another parent keeps them.
Edit or regenerate the deployment to relocate roles. Internal node names and
namespaces are protected from process-wide `__node`/`__ns` remaps while global
parameters (including `use_sim_time`) and topic remappings remain available.
ROS parameter files evaluate launch substitutions before ROS validation;
discovery deployments use their static schema.

Loading rescans saved resources and uniquely matches only
saved roles; new ambient devices do not join and alias renumbering does not
change roles. Missing/replaced identities fail. Available serial/product identity
is combined with interface, wire protocol and endpoint constraints. Missing or
nonunique identity cannot prove a globally permanent physical device ID.

The file saves validated inputs, not factory objects, cleanup callbacks or old
fingerprints. Fresh SDK factories preserve FD recipes, O30 nondefault addresses,
L30 Node IDs and the current scan fingerprint across open/retries/recovery.
L30 physical side is shown while constructor side remains not applicable.
Generated selectors do not lock firmware versions; stop/cleanup before upgrades
and start a new discovery session.

Discovery defaults to `autostart=true`; file startup preserves its saved
value unless explicitly overridden. `autostart:=false` still scans/saves, then
keeps unconfigured lifecycle nodes running for external management. It does not
open runtime devices or exit after scanning. Discovery/saving is not control
readiness: check active, runtime verified capabilities and current state.
Multi-hand paths use the saved namespace, e.g. `/l6l/linkerbot_hand/state/angles`.

## Advanced settings

Both discovery launch files accept `discovery_config:=/path/to/settings.yaml`,
containing SDK `DiscoveryConfig` fields without a deployment schema:

```yaml
backends: [socketcan]
channels: [can0, can1]
total_timeout_s: 30.0
l30_node_ids: [13]
o30_request_ids: [23]
```

The supported SLCAN templates are Windows CAN FD (`probe_protocols: [can_fd]`); PCAN templates select classic CAN or FD according to adapter capability.

PCAN/SLCAN sections support native `channels`, `bitrate`, `data_bitrate`,
`probe_protocols: [can, can_fd]`, scalar `bus_options` and `can.BitTimingFd`
fields under `fd_timing`. SLCAN `bus_options.tty_baudrate` is the serial rate,
separate from CAN rate. MiniCANFD supports `library_path`, device-to-channel
`linux_channels` and SDK `CANFDConfigOptions` under `config`. Relative library
paths resolve against the settings/deployment directory. Per-hand `parameters`
use existing runtime names; manual product/transport fields are forbidden.
Conflicting launch/file channel scopes fail instead of expanding scope.

Backend omission uses SDK platform defaults: SocketCAN (classic CAN/CAN FD) and
MiniCANFD on Linux; PCAN (classic CAN/CAN FD), MiniCANFD and SLCAN (CAN FD) on
Windows. Explicit backends only filter these sources. Libraries, permissions, configured interfaces
and adapter firmware must be available. The scan budget is soft; vendor calls
and required cleanup can take longer. No runtime rescan, hotplug substitution
or interactive prompt is provided. The documented ROS installation targets Ubuntu 22.04/Humble or Ubuntu 24.04/Jazzy; Windows adapter support in the SDK
does not establish a validated Windows ROS deployment.

Without explicit MiniCANFD channel filters, Linux probes channel 0 then conditionally channel 1;
see [automatic selection rules](manual_connection.md#minicanfd). Fixed templates deliberately override this scope.

Configuration templates and fixed deployments: [examples](discovery_examples.md). Locate failures by backend/interface/endpoint/role using [discovery troubleshooting](discovery_troubleshooting.md).

[Back to overview](getting_started.md) · [简体中文](zh/discovery.md)
