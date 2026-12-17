#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
source "$HOME/tb3_tools/pi_env.sh"
[[ -n "${ROS_DISCOVERY_SERVER:-}" ]] || { echo 'Discovery endpoint missing; sync from VM first.' >&2; exit 1; }
if pgrep -f '[r]os2 launch turtlebot3_bringup|[/]turtlebot3_ros|[/]ld08_driver/ld08_driver' >/dev/null; then
    echo 'Bringup or LiDAR already running; refusing duplicate.' >&2; exit 1
fi
[[ -c /dev/ttyACM0 ]] || { echo 'OpenCR /dev/ttyACM0 missing.' >&2; exit 1; }
echo "[TB3] Discovery: $ROS_DISCOVERY_SERVER | No movement commands are sent by this launcher."
exec ros2 launch turtlebot3_bringup robot.launch.py use_sim_time:=false
