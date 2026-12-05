# mecanumbot_planner_ui

Browser UI for Part 4: select planning criteria, visualise paths, and drive the
robot. Pattern matches the onboard `mecanumbot_web` stack (Flask inside an
rclpy node).

## Run (Docker sim)

With the simulation already up (`sim.launch.py`):

```bash
ros2 launch mecanumbot_planner_ui ui.launch.py
```

Open <http://localhost:8090>.

## What it does

| Control | Behaviour |
| --- | --- |
| Criteria radios | Shortest / Safest / Smoothest / Combined (our four planners; Nav2's NavFn is not offered) |
| Combined weights | Safety and Smoothness sliders, 0 to 1. On release they set `Combined.safety_preference` / `Combined.smoothness_preference` on `planner_server`; the next Combined plan uses them. Path length always counts; both 0 gives the Shortest path |
| Map click-drag | Sets goal pose (press = position, drag = yaw) |
| Set initial pose | Next click-drag publishes `/initialpose` for AMCL instead of a goal |
| Route set + Route + Load | Fills start/goal from `mecanumbot_sim_env` scenario YAML. Only the sets made for the running map are offered (see below). Load does not move the robot |
| Compare all | `ComputePathToPose` for every planner, coloured overlays |
| Drive | `NavigateToPose` with `navigate_to_pose_<planner>.xml` |
| Cancel | Cancels the active NavigateToPose goal |

Harness colours: Shortest blue, Safest green, Smoothest red, Combined purple.

The weights live on `planner_server`, not in the UI: a new Nav2 launch starts
again from the values in `nav2_params.yaml` (both `1.0`), and the sliders
reload them. With a smoothness weight above 0, Combined searches with the
travel direction in each cell, so it plans much slower than the others (up to
about 1 s per plan on `AI_dept` on a desktop PC).

NavFn still runs in `planner_server` and stays the baseline in
`plan_scenarios`, `drive_scenarios` and `mecanumbot_eval`; it is only hidden
from the UI.

## Parameters

Defaults are in `config/ui_params.yaml` (Docker sim / `localization:=none`):

| Parameter | Default |
| --- | --- |
| `host` / `port` | `0.0.0.0` / `8090` |
| `map_topic` | `map` |
| `odom_topic` | `/mecanumbot/odom` |
| `plan_topic` | `plan` |
| `initial_pose_topic` | `initialpose` |
| `navigate_action` | `navigate_to_pose` |
| `compute_path_action` | `compute_path_to_pose` |
| `pose_source` | `odom` (use `tf` with AMCL on the real robot) |
| `map_frame` / `base_frame` | `map` / `mecanumbot/base_link` |
| `behavior_trees_dir` / `scenarios_dir` | `mecanumbot_sim_env` share paths |
| `map_name` | `auto`: the running map's name, from `map_server`'s `yaml_filename` (also a launch argument) |
| `map_server_node` | `map_server` |
| `planner_server_node` | `planner_server` (holds the Combined weights) |

The UI can't switch the map: the map, Gazebo's walls and the robot's pose all
come from the simulation or robot launch. It offers only the route sets whose
`map:` field matches the running map, and Load refuses a set for another map.
If the map is not known, or no route set was made for it, every set is offered
and the hint under the button says so. If `map_server`'s file has a different
name from the route set (for example on another robot), pass the name:
`ros2 launch mecanumbot_planner_ui ui.launch.py map_name:=AI_dept`.

Compose binds `127.0.0.1:8090` (no login; LAN exposure is intentional risk, same
policy as `mecanumbot_web`).

## Lab / Orin notes

On the robot the UI runs on the Orin itself (`robot/start_ui.sh`, with
`use_sim_time:=false pose_source:=tf`) and is opened from a laptop browser; see
[robot/README.md](../robot/README.md). Set the AMCL initial pose with the
**Set initial pose** button. Compare is refused while a goal is active, and the
thick active path only shows plans of the UI's own NavigateToPose goal.

## Tests

```bash
cd /ws/src/mecanumbot-path-planner
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  PYTHONPATH=mecanumbot_planner_ui:$PYTHONPATH \
  python3 -m pytest mecanumbot_planner_ui/test -q
```
