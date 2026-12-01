# Same environment as the robot's autostart.sh, plus our workspace on top.
# Source it in every robot shell: source robot/env.sh
PATHCRIT_WS="${PATHCRIT_WS:-$HOME/pathcrit_ws}"

source /opt/ros/humble/setup.bash
source "$HOME/mecanumbot_ws/install/setup.bash"
if [[ -f "$PATHCRIT_WS/install/setup.bash" ]]; then
  source "$PATHCRIT_WS/install/setup.bash"
fi

export ROS_DOMAIN_ID=19
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
