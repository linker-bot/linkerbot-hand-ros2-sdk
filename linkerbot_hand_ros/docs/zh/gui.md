# ROS 2 灵巧手 Web 上位机

加载工作区后运行：

```bash
ros2 launch linkerbot_hand_gui hand_gui.launch.py
```

浏览器打开 http://127.0.0.1:7091 。同一 ROS 域的驱动会上报设备，查询和控制按选中的节点路由。需要同时启动驱动时添加 `start_drivers:=true`。操作与模型安装见[上位机说明](../../../linkerbot_hand_gui/README.md)。
