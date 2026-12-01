#!/usr/bin/env bash
# Planner UI on the robot, against the real clock and AMCL's map -> base_link.
# Open http://<robot-ip>:8090 from a laptop on the same network.
set -e

source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
exec ros2 launch mecanumbot_planner_ui ui.launch.py use_sim_time:=false pose_source:=tf
