#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/tb3_tools/vm_env.sh"
if pgrep -A -f '[a]sync_slam_toolbox_node|[s]ync_slam_toolbox_node|[/]nav2_amcl/amcl|[/]nav2_map_server/map_server|[/]component_container[^ ]*.*nav2_container|[m]ock_arena_demo.py' >/dev/null; then
    echo 'SLAM/localization/mock already running. Stop the original session first.' >&2; exit 1
fi
# Keep one DDS participant alive while Pi calibrates and discovery converges.
python3 "$HOME/tb3_tools/check_mapping_input.py" --timeout 90
exec ros2 launch "$HOME/tb3_tools/navigation.launch.py"
