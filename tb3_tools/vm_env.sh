# Source this file; validates the selected network without starting any process.
if ! _tb3_env="$(python3 "$HOME/tb3_tools/tb3_network.py" env vm)"; then
    unset ROS_DISCOVERY_SERVER
    return 1 2>/dev/null || exit 1
fi
eval "$_tb3_env"
unset _tb3_env
