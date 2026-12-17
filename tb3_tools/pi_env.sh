# Source this file. Configuration is synchronized by the VM before bringup.
if ! _tb3_env="$(python3 "$HOME/tb3_tools/tb3_network.py" env pi)"; then
    unset ROS_DISCOVERY_SERVER
    return 1 2>/dev/null || exit 1
fi
eval "$_tb3_env"
unset _tb3_env
