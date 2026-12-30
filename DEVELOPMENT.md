# 本地开发检查

先按[安装](linkerbot_hand_ros/docs/zh/quick_start.md)或[更新](linkerbot_hand_ros/docs/zh/update.md)
用 pip 安装 Hand SDK，构建消息包及所有消费者。
依赖更新后重新构建，不从另一 Python 环境借用已生成的 ROSIDL 类型。

在独立测试终端、仓库根目录运行：

先设置 `export LINKERBOT_ROS_DISTRO=humble` 或 `export LINKERBOT_ROS_DISTRO=jazzy`。

```bash
source "/opt/ros/${LINKERBOT_ROS_DISTRO}/setup.bash"
source "$HOME/venvs/linkerbot-hand-${ROS_DISTRO}/bin/activate"
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')${PYTHONPATH:+:$PYTHONPATH}"
source "$HOME/linkerbot_${ROS_DISTRO}_ws/install/setup.bash"
cd "$HOME/linkerbot_${ROS_DISTRO}_ws/src/linkerbot-hand-ros"
python -m pip install pytest pytest-asyncio ruff
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python -m pytest -q linkerbot_hand_ros/tests linkerbot_hand_msgs/test
python -m pytest -p asyncio --asyncio-mode=auto -q linkerbot_hand_gui/test
ruff check .
ruff format --check .
```

驱动 pytest 默认使用 Domain 87 和本机发现，保留显式设置的环境变量。启动时探测
5 秒，为启动期间的发现公告重发留出时间；发现其他 ROS 节点就停止并提示更换域号，
87 只是默认值，不保证长期空闲。
并行测试进程需指定不同的空闲域；pytest-xdist worker 使用基础域号加 worker 序号，
例如基础域 87 对应 `gw0=87`、`gw1=88`。建议在 Linux 上选用 1–101 范围内的域号，
并避免与其他测试任务重叠。探测仅检查启动窗口，不能阻止其他进程随后加入。

测试使用替身/内存协议验证软件行为；适配器通信、真实受压响应和机械动作需要对应硬件验证。
命令发送、完整触觉与 ROS 发布频率的测试方法见[频率测试](linkerbot_hand_ros/docs/zh/frequency_benchmark.md)。
变更记录通过 Git 历史及对应 PR 查看。

SDK 2.1.1 在 Linux 可额外验证原生 MiniCANFD 的设备占用、关闭重试和多手回滚。
复用配套 Transport C++ 源码中的 ABI 测试库，使用绝对路径设置
`LINKERBOT_MINICANFD_TEST_FIXTURE`（Docker 检查也会读取该变量）：

```bash
c++ -std=c++17 -pthread -shared -fPIC \
  /path/to/linkerbot-transport-cpp/tests/vendor_canfd_fixture.cpp -o /tmp/libvendor-fixture.so
export LINKERBOT_MINICANFD_TEST_FIXTURE=/tmp/libvendor-fixture.so
```

指定测试库后重新执行 pytest；未设置时跳过这组原生生命周期用例。该库只在内存回送帧。

## Docker 验证 Humble 与 Jazzy

安装 Docker 并确保当前用户能访问 Docker daemon。宿主机无需安装 ROS 或 Python 依赖。
SDK 2.1.1 使用同次构建的两个完整 wheel（Transport/Hand），每个目录只放所需 Python
版本与架构对应的两个 wheel：

```bash
bash tests/docker/run.sh humble --wheels /path/to/cp310-wheels
bash tests/docker/run.sh jazzy --wheels /path/to/cp312-wheels
```

日常 CI 每轮解析 Hand 和 Transport 的 Python、C++ 四个仓库各自的默认分支，两个 ROS 发行版使用同一组提交。
仅官方仓库内部的 `release/*` PR 优先联测各依赖仓中的同名分支。某仓库没有同名分支时使用它的默认分支，网络错误则直接失败。
本地源码联测可从该轮的 `sources.log` 取出四个 SHA，检出对应提交。源码模式校验本次构建的版本，`--wheels` 模式仍要求两个 SDK 均为 2.1.1。
将四个 GitHub 仓库放在同一父目录，按以下方式运行：

```bash
deps="$HOME/linkerbot_deps"
bash tests/docker/run.sh humble "$deps/linkerbot-transport" "$deps/linkerbot-hand-python-sdk"
bash tests/docker/run.sh jazzy "$deps/linkerbot-transport" "$deps/linkerbot-hand-python-sdk"
```

默认在各自 Python 仓库的同级目录查找 `linkerbot-transport-cpp` 和 `linkerbot-hand-cpp-sdk`。
其他目录布局可以设置 `LINKERBOT_TRANSPORT_CPP`、`LINKERBOT_HAND_CPP` 绝对路径。
容器仅构建 Hand 所需的 Transport 原生绑定，自动编译上述 MiniCANFD 测试库。
这份测试构建不能用于同时运行 Arm 和 Hand。两种运行方式都可追加报告目录参数，
默认写入 `tests/docker/results/<发行版>`。GitHub Actions 的依赖选择和手动指定 SHA 的方式见
[CI 说明](.github/CI.md)。

脚本分别使用官方 `ros:humble-ros-base`（Ubuntu 22.04）和 `ros:jazzy-ros-base`
（Ubuntu 24.04）构建测试镜像，通过 rosdep 安装三个包的系统依赖，在独立 Python
环境中安装指定的 SDK、编译消息包/驱动/GUI，并运行三个包的测试。
源码以只读方式挂载，构建发生在容器内；容器退出后自动删除。脚本使用传入目录的
当前内容，不自动更新依赖，测试前应确认其分支及提交。
测试容器使用本机发现，默认域号 87；可在运行前设置 `ROS_DOMAIN_ID` 更换基础域号，
同样会检查是否已有其他 ROS 节点。

Jazzy 测试容器使用 Cyclone DDS，Humble 使用 Fast DDS 的 UDPv4 传输。生命周期启动和域占用检查在独立
Python 进程中创建 ROS context，并继承选定的测试域，避免整套测试反复初始化后的
发现状态影响跨进程验证。检查保留实际服务、事件与域占用断言，不重发生命周期变更。

默认从 Docker Hub 获取基础镜像；需要使用镜像源时可通过 `ROS_TEST_BASE_IMAGE`
指定同一 ROS 发行版的基础镜像。构建会读取标准 `HTTP_PROXY`、`HTTPS_PROXY` 和
`NO_PROXY` 环境变量；Linux 上若代理只监听宿主 localhost，可设置
`ROS_TEST_BUILD_NETWORK=host`，仅让镜像构建使用宿主网络，测试容器仍使用独立网络。
测试不连接硬件或打开 GUI 图形窗口，不能代替实机与模型预览验证。
