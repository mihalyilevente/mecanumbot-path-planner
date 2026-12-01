#!/usr/bin/env bash
# Start the robot's Nav2 stack with our planners loaded. Run on the robot, after
# the base stack is up without its own Nav2 (see robot/README.md).
set -e

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

if ! ros2 pkg prefix mecanumbot_path_planner > /dev/null 2>&1; then
  echo "mecanumbot_path_planner not found; build $PATHCRIT_WS first" >&2
  exit 1
fi

export NAV2_PARAMS_FILE="$repo/robot/nav2_params.yaml"
echo "NAV2_PARAMS_FILE=$NAV2_PARAMS_FILE"
echo "Check the log below says 'Chosen map setting: AI_dept'."
exec ros2 launch mecanumbot_bringup nav2.launch.py
