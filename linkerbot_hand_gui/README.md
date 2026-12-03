# ROS 2 灵巧手 Web 上位机

在已加载 ROS 和工作区环境的终端启动。网页及三维渲染组件随包安装，操作电脑只需要浏览器。

```bash
ros2 launch linkerbot_hand_gui hand_gui.launch.py
```

打开 http://127.0.0.1:7091 。上位机会等待同一 ROS_DOMAIN_ID 下的驱动，按完整节点名显示多只手。启动、选中设备和重新连接时均不会发送运动目标。查看角度和触觉使用已有驱动的状态话题，调整查询频率会修改该驱动的参数。拖动滑块向所选设备发送目标。

如需同时启动驱动并发现设备，可运行以下命令。多手机制默认写出当前目录的 hands.yaml，指定 output 可选择新的保存路径。关闭这个 launch 会一并停止它启动的驱动；单独启动上位机时，关闭网页服务只释放自身的 ROS 和 HTTP 资源。

```bash
ros2 launch linkerbot_hand_gui hand_gui.launch.py start_drivers:=true
```

端口可通过 port:=7092 修改。关节与触觉控制可独立使用；有可用三维模型的型号可在页面点击“获取模型”。模型安装在运行上位机的电脑上。

如果驱动 launch 报 `No module named linkerbot_hand`，请先加载安装了 Hand SDK 的虚拟环境和工作区。系统提供的 ros2 脚本可能固定使用系统 Python，可用虚拟环境的解释器运行：

```bash
python /opt/ros/"$ROS_DISTRO"/bin/ros2 launch linkerbot_hand_ros multi_hand.launch.py discover:=true
```

开发前端时，在 frontend/ 下执行 npm ci、npm test 和 npm run build，再重新构建 ROS 包。

## 查看触觉数据

在设备列表选中目标手，打开触觉面板并启用触觉查询。使用已有驱动时，请在同一 ROS 域单独启动 Web 上位机。MiniCAN FD 的连接和采集参数见 [O30 触觉教程](../linkerbot_hand_ros/docs/zh/yuanchu.md)。

元触 `TSSP_YC` 提供每指 19 个 XYZ 点和设备上报的各轴合力。华威科面板按设备描述符显示 `fn` 阵列及可用的标量字段。选择手指和测点可核对对应数据。未显示数据时，可用 `ros2 topic list -t` 查找目标驱动的 `state/tactile_sensors`，再用 `ros2 topic hz` 检查该话题是否持续发布。
