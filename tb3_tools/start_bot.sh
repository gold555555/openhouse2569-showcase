#!/usr/bin/env bash
# Legacy manual sequence: run start_discovery.sh first to synchronize profiles.
# Prefer turtlebot.sh start mapping/navigation for managed Pi local discovery.
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/tb3_tools/vm_env.sh"
if ! ss -H -lun | grep -Eq ':11811[[:space:]]'; then
    echo 'Start the managed turtlebot.sh stack, or start_discovery.sh before this manual helper.' >&2; exit 1
fi
exec ssh -tt -o StrictHostKeyChecking=yes "${TB3_PI_HOST:-robot@100.64.0.20}" 'bash ~/tb3_tools/bot_bringup.sh'
