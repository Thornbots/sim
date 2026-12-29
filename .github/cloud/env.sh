#!/usr/bin/env bash
cd /workspaces/isaac_ros-dev
export PATH=$PATH:/opt/mcb-tools/bin HOME=/root GZ_IP=127.0.0.1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-101}
export THORNBOTS_REMOTE_DDS=false THORNBOTS_FOXGLOVE=false
source /opt/ros/jazzy/setup.bash
git config --global --add safe.directory '*'
OUT=$(realpath -m "${OUT:-evidence}")
mkdir -p "$OUT"
