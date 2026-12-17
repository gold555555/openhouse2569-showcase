#!/usr/bin/env bash
# One entry point for status, startup, shutdown, maps and LLM connection settings.
set -e
exec python3 "$HOME/tb3_tools/turtlebot_stack.py" "$@"
