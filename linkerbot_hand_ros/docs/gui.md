# ROS 2 hand Web console

In a terminal with the workspace sourced, run:

```bash
ros2 launch linkerbot_hand_gui hand_gui.launch.py
```

Open http://127.0.0.1:7091 in a browser. The console lists drivers in the same ROS domain, reads their existing state topics and routes edits to the selected hand. Changing a polling rate updates the driver for every subscriber. Closing this standalone launch leaves independently started drivers running.

To launch drivers and the console together, add `start_drivers:=true`. Discovery uses the multi-hand launcher and its deployment file options. Stopping that launch also stops the drivers it started. A 3D model is optional and can be downloaded from the device page for supported models.
