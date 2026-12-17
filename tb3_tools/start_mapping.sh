#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/tb3_tools/vm_env.sh"
if pgrep -f '[a]sync_slam_toolbox_node|[s]ync_slam_toolbox_node|[m]ock_arena_demo.py|[/]nav2_amcl/amcl|[/]nav2_map_server/map_server|[/]component_container[^ ]*.*nav2_container' >/dev/null; then
    echo 'SLAM, localization, map server or mock is already running. Stop it explicitly first.' >&2; exit 1
fi
if ! ss -H -lun | grep -Eq ':11811[[:space:]]'; then
    echo 'Start ~/tb3_tools/start_discovery.sh first.' >&2; exit 1
fi
python3 "$HOME/tb3_tools/check_mapping_input.py"
exec ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$HOME/mapper_params_tb3_real.yaml" use_sim_time:=false
