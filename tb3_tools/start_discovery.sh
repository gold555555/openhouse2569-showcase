#!/usr/bin/env bash
# Run on VM; synchronization changes configuration but does not start Pi nodes.
set -e
if pgrep -f '[f]ast-discovery-server' >/dev/null; then
    echo 'Discovery Server already running; refusing duplicate.' >&2; exit 1
fi
bash "$HOME/tb3_tools/sync_bot.sh"
source /opt/ros/jazzy/setup.bash
source "$HOME/tb3_tools/vm_env.sh"
[[ -n "${ROS_DISCOVERY_SERVER:-}" ]] || exit 1
exec fast-discovery-server -i 0 -l "${ROS_DISCOVERY_SERVER%:*}" -p 11811
