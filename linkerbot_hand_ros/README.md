# Linkerbot Hand ROS 2 user manual

English | [简体中文](README_zh.md)

Control L6, O6, O6B, L20Lite, L20, L30, O30 and A30 hands through ROS 2 topics and services.
Install Hand and Transport 2.1.1 from PyPI or matching local wheels with the native Hand bindings.
Each driver owns one SDK `HandDevice` for connection, polling and scheduling.
Applications use ROS interfaces without opening CAN again.

## Quick start

[Website manual overview](docs/getting_started.md)

[Install and read the first angles](docs/quick_start.md): choose Humble or Jazzy, install the SDK with pip,
build the packages and read device state.

## Connect a hand

- [Prepare interfaces](docs/connection.md), then [connect manually](docs/manual_connection.md): SocketCAN, MiniCANFD, model and side.
- [Automatic discovery and multi-hand deployment](docs/discovery.md): connect, save and reuse device bindings.
- [Adapter examples](docs/discovery_examples.md): PCAN, SLCAN, MiniCANFD and fixed deployment templates.

## Device features

- [Model ROS guide](docs/models.md): joint counts, speed/acceleration, current/torque and special operations.
- [Commands and Python examples](docs/examples.md): publish targets, read settings and use a persistent client.
- [Tactile fields](docs/force.md): matrices, normal/tangential fields, proximity and polling.
- [Web console](docs/gui.md): Multi-hand state, optional models and ROS control.

## ROS reference and integration

- [ROS API](docs/ros_api.md): topics, services, message semantics and QoS.
- [Lifecycle and parameters](docs/configuration.md): defaults, live rates, timeouts and recovery.
- [Application integration](docs/business_integration.md): readiness, feedback, arrival and cleanup.
- [Client waits](docs/client_waits.md): synchronous/asynchronous waits and executor requirements.
- [Frequency benchmark](docs/frequency_benchmark.md): distinguish dispatch, sampling and publication rates.

## Maintenance

- [Troubleshooting](docs/troubleshooting.md)
- [Update SDK and ROS](docs/update.md)
- [Local development checks](../DEVELOPMENT.md) (Chinese)
- [Hand Python manual](https://github.com/linker-bot/linkerbot-hand-python-sdk/blob/main/docs/en/src/reference/README.md)

Use the connected device's capabilities for joint order, ranges and interface support.
Acceptance, dispatch, protocol acknowledgement and mechanical arrival are separate stages;
arrival requires valid feedback from the current connection generation.

O30 YuanChu XYZ fields and existing TASHAN/JZG topics, units and polling are described in [the tactile integration guide (Chinese)](docs/zh/yuanchu.md). Rebuild all message consumers after updating `ForceSensorValue` (`element_count` and `component_count` are new).

A30 preview support requires the companion SDK; see the [A30 guide](docs/a30.md).

RS485: see the [L6/O6/L20 configuration guide](docs/rs485.md).
