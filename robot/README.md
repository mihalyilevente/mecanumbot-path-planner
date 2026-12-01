# Running on the real robot

Our planners and the planner UI on the Mecanumbot in the AI lab, on the
`AI_dept` map.

| File | What it is |
| --- | --- |
| `nav2_params.yaml` | The robot's `mecanumbot_custom_nav2_no_keepout.yaml` with our planners added to `planner_server` |
| `env.sh` | ROS environment of the robot's autostart, plus our workspace |
| `start_nav2.sh` | Starts the robot's Nav2 with `nav2_params.yaml` |
| `start_ui.sh` | Starts the planner UI on port 8090 |

`AI_dept.pgm`/`.yaml` here are identical to the robot's, so the scenario poses
in `mecanumbot_sim_env/scenarios/AI_dept.yaml` (the robot's own waypoints) are
real lab coordinates.

## One-time setup on the robot

```bash
ssh ubuntu@192.168.1.240
mkdir -p ~/pathcrit_ws/src && cd ~/pathcrit_ws/src
git clone https://github.com/mihalyilevente/mecanumbot-path-planner.git
cd ~/pathcrit_ws
source ~/pathcrit_ws/src/mecanumbot-path-planner/robot/env.sh
colcon build --symlink-install --parallel-workers 2 --packages-select \
  mecanumbot_path_planner mecanumbot_sim_env mecanumbot_planner_ui
```

The C++ build takes a few minutes on the Orin. Run the same `colcon build` again
after pulling changes.

## A session

The robot normally starts everything at boot, including its own Nav2. Stop that
and start the parts by hand, each in its own terminal (ssh or tmux), from
`~/pathcrit_ws/src/mecanumbot-path-planner`:

```bash
# 0. stop the autostart (bring it back at the end, see below)
sudo systemctl stop ros2.service

# 1. drivers, lidar, joystick, robot's web GUI -- without Nav2
source robot/env.sh
ros2 launch mecanumbot_bringup launch_mecanumbot_base.launch.py use_nav2:=false

# 2. Nav2 with our planners
robot/start_nav2.sh

# 3. planner UI
robot/start_ui.sh
```

In the log of 2 check `Chosen map setting: AI_dept` (it follows the Wi-Fi
SSID unless a map is pinned on the robot's web GUI `/maps` page) and that
`planner_server` configures `Shortest`, `Safest`, `Smoothest` and `Combined`.

Open <http://192.168.1.240:8090> on a laptop on the robot's network. The laptop
needs no ROS.

1. **Set initial pose**, then click where the robot stands on the map and drag
   the way it faces. AMCL needs this once after every Nav2 start. The robot
   marker should jump there and stay put while the lidar matches the walls.
2. Load a scenario pair or click a goal, **Compare all** to see the five paths.
3. **Drive** with the selected criterion. Keep the joystick in hand; the speed
   limits are the robot's own (0.24 m/s).

Do not use the Nav2 restart on the robot's web GUI (port 8080) during a
session: it relaunches Nav2 without `NAV2_PARAMS_FILE`, so our planners are
gone until `start_nav2.sh` is run again.

### Quick checks if something does not work

```bash
source robot/env.sh
ros2 param get /planner_server planner_plugins   # our five + GridBased
ros2 action list | grep navigate_to_pose
ros2 run tf2_ros tf2_echo map mecanumbot/base_link
ros2 topic hz /mecanumbot/scan
```

## Recording runs

With 1 and 2 running (the UI may stay open) and the initial pose set:

```bash
source robot/env.sh
ros2 run mecanumbot_sim_env drive_scenarios AI_dept --real --step \
  --only wp1_to_wp3 wp3_to_wp5 --planners Shortest Safest Smoothest
```

For every pair and planner the robot first drives itself to the start pose
(with its default tree), then drives the run with that planner's tree.
`--step` waits for Enter before each run, so the route can be checked for
people and chairs. The driven path is AMCL's pose, not odometry. Output goes to
`results/real_AI_dept_<time>/` in the same format as the simulation runs, so
`mecanumbot_eval` reads it as well. Copy it off the robot with
`scp -r ubuntu@192.168.1.240:pathcrit_ws/src/mecanumbot-path-planner/results .`

The start pose is only reached within the goal tolerance (0.3 m), so planned
lengths differ slightly between planners of the same pair.

## Afterwards

Stop 1-3 with Ctrl+C and give the robot back its normal boot stack:

```bash
sudo systemctl start ros2.service
```

## Keeping `nav2_params.yaml` up to date

It is a copy of the robot's file at Fortuz/mecanumbot `7b6068a`. If the robot's
parameters change, copy `mecanumbot_description/param/mecanumbot_custom_nav2_no_keepout.yaml`
again and put our `planner_server` block back in.
