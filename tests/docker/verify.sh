#!/usr/bin/env bash
set -eo pipefail

if [[ "${ROS_DISTRO}" != "${EXPECTED_ROS_DISTRO}" ]]; then
  echo "Base image ROS distribution ${ROS_DISTRO} does not match ${EXPECTED_ROS_DISTRO}" >&2
  exit 2
fi
# shellcheck source=/dev/null
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /venv/bin/activate
# The system ros2 launcher also needs the native packages in the venv.
venv_site=$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')
export PYTHONPATH="$venv_site${PYTHONPATH:+:$PYTHONPATH}"
python -c 'import os, sys, rclpy; print("ROS:", os.environ["ROS_DISTRO"], "Python:", sys.version, "rclpy:", rclpy.__file__)'
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-87}
export ROS_LOG_DIR=/tmp/ros-logs
export OPENBLAS_NUM_THREADS=1
python -c 'import os; print("Test domain:", os.environ["ROS_DOMAIN_ID"], "Localhost only:", os.environ["ROS_LOCALHOST_ONLY"])'
if [[ "${ROS_DISTRO}" == jazzy ]]; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  python -m pip install cffi
else
  export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
fi

mkdir -p /workspace/src/linkerbot-hand-ros /dependencies-src/transport /dependencies-src/hand /results
# Work on container-local copies; mounted source trees remain read-only.
tar -C /sources/ros --exclude='__pycache__' --exclude='node_modules' --exclude='*.egg-info' -cf - \
  linkerbot_hand_msgs linkerbot_hand_ros linkerbot_hand_gui tests pyproject.toml \
  README.md README_zh.md DEVELOPMENT.md | tar -C /workspace/src/linkerbot-hand-ros -xf -
wheel_dir=/sources/wheels
if [[ ! -d "$wheel_dir" ]]; then
  # The transport build needs setup.py and native/ as well as the Python package.
  for dependency in transport hand; do
    inputs=(pyproject.toml README.md LICENSE src)
    if [[ "$dependency" == transport ]]; then inputs+=(NOTICE setup.py native); fi
    tar -C "/sources/$dependency" --exclude='__pycache__' --exclude='*.egg-info' \
      -cf - "${inputs[@]}" | tar -C "/dependencies-src/$dependency" -xf -
  done
  export LINKERBOT_TRANSPORT_CPP=/sources/transport-cpp
  export LINKERBOT_HAND_CPP=/sources/hand-cpp
  export LINKERBOT_ALLOW_PARTIAL_NATIVE=1
  export CMAKE_BUILD_PARALLEL_LEVEL=3
  wheel_dir=/tmp/wheels
  python -m pip wheel --no-deps -w "$wheel_dir" /dependencies-src/transport /dependencies-src/hand
  export LINKERBOT_MINICANFD_TEST_FIXTURE=/tmp/libvendor-fixture.so
  c++ -std=c++17 -pthread -shared -fPIC "$LINKERBOT_TRANSPORT_CPP/tests/vendor_canfd_fixture.cpp" \
    -o "$LINKERBOT_MINICANFD_TEST_FIXTURE"
fi
shopt -s nullglob
transport_wheels=("$wheel_dir"/linkerbot_transport-*.whl)
hand_wheels=("$wheel_dir"/linkerbot_hand-*.whl)
shopt -u nullglob
if [[ ${#transport_wheels[@]} -ne 1 || ${#hand_wheels[@]} -ne 1 ]]; then
  echo "Provide exactly one Transport wheel and one matching Hand wheel" >&2
  exit 2
fi
python -m pip install "${transport_wheels[0]}" "${hand_wheels[0]}"
python -m pip check
python -I - "${transport_wheels[0]}" "${hand_wheels[0]}" <<'PYSDK'
import sys
from importlib.metadata import version
from pathlib import Path

from linkerbot_hand import SUPPORTED_MODELS
from linkerbot_transport import _native

for wheel in map(Path, sys.argv[1:]):
    package, built_version, _ = wheel.name.split("-", 2)
    # Only source builds track development versions. Prebuilt release wheels
    # must still match the SDK pair required by the installed ROS package.
    expected = "2.1.1" if wheel.parent == Path("/sources/wheels") else built_version
    installed = version(package)
    print(package, installed)
    if installed != expected:
        raise SystemExit(f"{package}: expected {expected}, installed {installed}")
assert {"O6B", "A30"}.issubset(SUPPORTED_MODELS)
assert _native.hand_classic and _native.hand_fd and _native.hand_modbus and _native.hand_schedule
assert _native.hand_hop_tactile_pages, "Transport lacks the matching HOP tactile bindings"
PYSDK

cd /workspace
rosdep check --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}"
python -m colcon --log-base /results/colcon-log build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE="$(command -v python)"
source install/setup.bash
python -c 'import linkerbot_transport, linkerbot_hand; print("Python dependencies: OK")'
ros2 pkg prefix linkerbot_hand_msgs
ros2 pkg prefix linkerbot_hand_ros
ros2 pkg prefix linkerbot_hand_gui
ros2 pkg executables linkerbot_hand_gui
python "$(command -v ros2)" launch linkerbot_hand_ros hand.launch.py --show-args
python "$(command -v ros2)" launch linkerbot_hand_gui hand_gui.launch.py --show-args
ros2 interface show linkerbot_hand_msgs/msg/HandJointCommand
for package in linkerbot_hand_msgs linkerbot_hand_ros linkerbot_hand_gui; do
  test -f "$(ros2 pkg prefix "$package")/share/${package}/LICENSE"
done

cd src/linkerbot-hand-ros
python -m pytest -q -ra -p pytest_timeout -p pytest_cov.plugin \
  linkerbot_hand_ros/tests linkerbot_hand_msgs/test \
  --timeout=60 --junitxml=/results/pytest.xml \
  --cov=linkerbot_hand_ros --cov=linkerbot_hand_gui \
  --cov-report=term-missing:skip-covered --cov-report=xml:/results/coverage.xml "$@"
python -m pytest -p asyncio --asyncio-mode=auto -q -ra -p pytest_timeout -p pytest_cov.plugin \
  linkerbot_hand_gui/test --timeout=60 --junitxml=/results/gui-pytest.xml \
  --cov-append --cov=linkerbot_hand_gui --cov-report=xml:/results/coverage.xml "$@"
