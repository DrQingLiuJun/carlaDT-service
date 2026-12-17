#!/usr/bin/env bash
set -e
car=$1
export ROS_DOMAIN_ID=$2 ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
for overlay in "$HOME/ros2_ws/install" "$HOME/yahboomcar_ros2_ws/yahboomcar_ws/install"; do
    if test -f "$overlay/local_setup.bash"; then source "$overlay/local_setup.bash"; fi
done
if test -f "$HOME/Rosmaster/rosmaster/servo_init.bash"; then
    source "$HOME/Rosmaster/rosmaster/servo_init.bash"
fi
test -c /dev/ttyUSB0
# The vendor launcher may already be using the serial controller on an upgraded car.
if command -v fuser >/dev/null && fuser -s /dev/ttyUSB0; then
    echo 'The chassis serial port is already in use' >&2
    exit 75
fi
exec /opt/ros/humble/bin/ros2 run yahboomcar_bringup Ackman_driver_A1 --ros-args -r "__ns:=/$car"
