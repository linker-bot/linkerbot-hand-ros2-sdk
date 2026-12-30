# ROS 2 hand Web console

In a terminal with the workspace sourced, run:

```bash
ros2 launch linkerbot_hand_gui hand_gui.launch.py
```

Open http://127.0.0.1:7091 in a browser. The console lists drivers in the same ROS domain, reads their existing state topics and routes edits to the selected hand. Changing a polling rate updates the driver for every subscriber. Closing this standalone launch leaves independently started drivers running.

To launch drivers and the console together, add `start_drivers:=true`. Discovery uses the multi-hand launcher and its deployment file options. Stopping that launch also stops the drivers it started. A 3D model is optional and can be downloaded from the device page for supported models.

## Resuming control

- The fixed-pose test holds the measured pose captured at start. Live measurements update the display, never the target. The test aims for an average of `angles_hz` commands per second. It waits for confirmation before each subsequent command and can shorten the wait after a brief delay. After a long pause it resets the schedule without replaying missed commands.
- Only an explicit start opens a lease. After ROS stops the test, refresh the device state and explicitly start a new test if needed. A delayed renewal cannot start one.
- A single slider changes one value in a full-hand command. When polling is off and a previous target is no longer valid (for example after pause/resume or a browser handoff), the console requests one fresh `get_angles` reading. If the read fails or the device changes, no target is sent. Wait for the device to reconnect or enable angle polling before retrying.
- If a CAN mode change fails verification, check the reported device identity and active frame format before reconfiguring the driver. A discovered device that changed frame format needs fresh discovery before the next configuration.
