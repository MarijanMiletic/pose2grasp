#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
if [ -f "/root/pose2grasp_ros2/install/setup.bash" ]; then
    source "/root/pose2grasp_ros2/install/setup.bash"
fi

exec "$@"
