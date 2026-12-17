#!/usr/bin/env bash
set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/llm_robot_ws/install/setup.bash"
source "$HOME/vlm_bridge_ws/install/setup.bash"
source "$HOME/tb3_tools/vm_env.sh"
set -u
VM_TAILSCALE_IP="$(tailscale ip -4 2>/dev/null | head -n1 || true)"
if test -z "$VM_TAILSCALE_IP"; then echo '[STOP] Tailscale is not ready'; exit 1; fi
export VLM_BRIDGE_BIND="$VM_TAILSCALE_IP"
echo "[READY] VLM Bridge URL: ws://$VM_TAILSCALE_IP:8766"
echo '[NOTE] Launch only one VLM Bridge node; Ctrl+C stops this VLM node.'
exec ros2 run vlm_bridge vlm_bridge_node
