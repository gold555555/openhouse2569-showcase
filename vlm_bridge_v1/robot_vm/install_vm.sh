#!/usr/bin/env bash
set -euo pipefail
SOURCE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$HOME/vlm_bridge_ws"
if ! test -f /opt/ros/jazzy/setup.bash; then echo '[STOP] ROS2 Jazzy not found'; exit 1; fi
set +u
source /opt/ros/jazzy/setup.bash
set -u
for cmd in colcon; do command -v "$cmd" >/dev/null || { echo "[STOP] Missing $cmd"; exit 1; }; done
python3 - <<'PY'
import importlib.util
assert importlib.util.find_spec('websockets'), 'Missing python3-websockets'
assert importlib.util.find_spec('rclpy'), 'Missing ROS2 rclpy'
PY
mkdir -p "$WS/src"
if test -e "$WS/src/vlm_bridge"; then
  echo '[STOP] Existing vlm_bridge package found. Not overwriting.'
  exit 1
fi
cp -a "$SOURCE_DIR/vlm_bridge" "$WS/src/vlm_bridge"
cd "$WS"
colcon build --packages-select vlm_bridge --symlink-install
printf '\n[OK] Workspace created: %s\n' "$WS"
printf '[NEXT] source /opt/ros/jazzy/setup.bash && source ~/vlm_bridge_ws/install/setup.bash\n'
printf '[NOTE] This is separate from start_vr_stack.sh. No auto-start changes.\n'
