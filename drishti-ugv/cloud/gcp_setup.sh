#!/usr/bin/env bash
# Install ROS 2 Jazzy and build the workspace on a fresh Ubuntu 24.04 VM.
# Safe to run again. Usage: bash cloud/gcp_setup.sh   (from the drishti-ugv folder)
set -eo pipefail
cd "$(dirname "$0")/../ugv_ws"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    sudo apt-get update -qq
    sudo apt-get install -y -qq curl lsb-release software-properties-common
    sudo add-apt-repository -y universe
    sudo curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update -qq
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -qq \
        ros-jazzy-ros-base ros-jazzy-navigation2 ros-jazzy-rtabmap-ros \
        ros-jazzy-grid-map ros-jazzy-vision-msgs ros-jazzy-cv-bridge \
        ros-jazzy-ros-gz ros-jazzy-xacro \
        ros-jazzy-rosbag2-storage-mcap libegl1 libgl1-mesa-dri \
        python3-colcon-common-extensions python3-rosdep g++
fi

source /opt/ros/jazzy/setup.bash
[ -d /etc/ros/rosdep/sources.list.d ] || sudo rosdep init
rosdep update --rosdistro jazzy > /dev/null
rosdep install --from-paths src --ignore-src -y -r

colcon build --symlink-install
python3 tools/run_checks.py

# The two C++ suites that run_checks.py leaves to a compiler.
for pair in drishti_safety:supervisor_core drishti_traversability:traversability_core; do
    pkg=src/${pair%%:*}; core=${pair##*:}
    g++ -std=c++17 -I"$pkg/include" "$pkg/src/$core.cpp" "$pkg/test/test_$core.cpp" -o "/tmp/test_$core"
    "/tmp/test_$core"
done
python3 ../../prototype/tools/check_parity.py
command -v nvidia-smi > /dev/null && nvidia-smi --query-gpu=name,driver_version --format=csv
echo "SETUP OK"
