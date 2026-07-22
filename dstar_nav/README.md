# dstar_nav — integration guide

This package has two nodes:
- `dstar_planner` — incremental D* Lite global planner. Subscribes to `/map`, publishes `/global_plan`.
- `dstar_tracker` — pure-pursuit controller. Subscribes to `/global_plan`, publishes `/cmd_vel`.

Both read the robot's pose from **TF** (`map` → `base_footprint`), not from `/odom` directly.

---

## 0. Before you touch any code — figure out what's already running

Walk in, don't assume anything, and check what's actually on the machine:

```bash
ros2 --version
echo $TURTLEBOT3_MODEL          # should print burger / waffle / waffle_pi
printenv ROS_DOMAIN_ID          # note it, in case multiple machines are on the same network
```

If the Gazebo world is already set up as promised, someone will hand you a launch command (or a launch file) that starts:
1. Gazebo with the maze world + the TurtleBot spawned in it
2. `robot_state_publisher` (publishes the robot's URDF/TF tree)
3. Either **SLAM** (`slam_toolbox`) building `/map` live, or a **static map** served by `nav2_map_server` + `amcl` for localization

Run it, then in a **new terminal** check the world is alive:

```bash
ros2 topic list
```

You want to see, at minimum: `/cmd_vel`, `/odom`, `/scan`, `/map`, `/tf`, `/tf_static`. If `/map` isn't there yet, SLAM hasn't started or hasn't published its first map — wait a few seconds and check again.

**Critical check — does the TF chain exist?**

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

If this prints a transform (repeating every second or so), you're good — the planner and tracker can use it directly. If it errors with something like `"map" passed to lookupTransform argument target_frame does not exist`, then either:
- SLAM/AMCL isn't running yet, or
- your robot's base frame isn't called `base_footprint` — check with:
  ```bash
  ros2 run tf2_tools view_frames
  # or, without extra deps:
  ros2 topic echo /tf_static --once
  ```
  Look for the actual frame name (could be `base_link` on some TurtleBot3 configs) and pass it as a parameter later (see step 5).

---

## 1. Create the package in their workspace

Find their existing workspace (likely `~/turtlebot3_ws` or similar — check `ros2 pkg prefix turtlebot3_gazebo` if unsure, then look at the sibling `src/` folder). Then:

```bash
cd ~/turtlebot3_ws/src        # adjust to the actual workspace
```

Copy this whole `dstar_nav/` folder in here (via USB/git/scp — however you're moving files onto that PC). The folder structure must look like:

```
turtlebot3_ws/src/dstar_nav/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/dstar_nav
├── launch/dstar_nav.launch.py
└── dstar_nav/
    ├── __init__.py
    ├── dstar_lite_planner.py
    └── tracker.py
```

## 2. Build it

```bash
cd ~/turtlebot3_ws
colcon build --packages-select dstar_nav
source install/setup.bash
```

Do the `source install/setup.bash` in **every new terminal** you open from now on (or add it to `~/.bashrc` once so you don't forget).

If `colcon build` complains about missing `tf2_ros` or similar, install it:
```bash
sudo apt install ros-$ROS_DISTRO-tf2-ros ros-$ROS_DISTRO-tf-transformations
```
(replace `$ROS_DISTRO` with `humble`/`iron`/`jazzy` — whatever's installed, check with `echo $ROS_DISTRO`).

## 3. Sanity-check the nodes run at all

Before wiring anything together, just check they start without crashing:

```bash
ros2 run dstar_nav dstar_planner
```
You should see: `[dstar_lite_planner_node]: D* Lite Planner Initialized.` Ctrl+C to stop.

```bash
ros2 run dstar_nav dstar_tracker
```
You should see: `[diff_drive_tracker]: Tracker Initialized.` Ctrl+C to stop.

If either fails with `ModuleNotFoundError`, you likely forgot to source `install/setup.bash` in that terminal.

## 4. Launch both together (this is what you'll actually use)

```bash
ros2 launch dstar_nav dstar_nav.launch.py
```

This starts both nodes with `use_sim_time:=true` (so their clocks match Gazebo's sim clock, not your wall clock) and default parameters. Leave this running in its own terminal — you'll watch its log output while the robot moves.

If your robot's base frame isn't `base_footprint` (check step 0), override it:
```bash
ros2 launch dstar_nav dstar_nav.launch.py robot_base_frame:=base_link
```

## 5. Give it a goal

**Option A — RViz2 (recommended, visual):**
```bash
rviz2
```
Add these displays (`Add` button, bottom left):
- `Map` → topic `/map`
- `Path` → topic `/global_plan` (this is your D* Lite path — watch it appear/update)
- `TF`
- `RobotModel`
- `LaserScan` → topic `/scan` (optional, just to see what the robot sees)

Set the **Fixed Frame** (top left of the Displays panel) to `map`.

Then click the **"2D Goal Pose"** button in the RViz toolbar, click a point on the map, and drag to set a direction. This publishes a `PoseStamped` to `/goal_pose` by default in most ROS 2 RViz configs — which is exactly the topic `dstar_planner` listens on. Watch the terminal running the launch file: you should see `New goal received; (re)initializing D* Lite.` followed by `D* Lite: full (re)initialization done.`

**Option B — command line (no RViz needed):**
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
"{header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}"
```
Change `x`/`y` to wherever you want the robot to go (in map-frame meters — look at the map in RViz to figure out reasonable coordinates, or check `/map`'s origin with `ros2 topic echo /map --once` and eyeball it).

## 6. Watch it work

In the terminal running the launch file, you should see a running log like:
```
[dstar_lite_planner_node]: New goal received; (re)initializing D* Lite.
[dstar_lite_planner_node]: D* Lite: full (re)initialization done.
[diff_drive_tracker]: Tracker Initialized.
...
[dstar_lite_planner_node]: Costmap delta detected: 12 cells changed, replanning.
...
[diff_drive_tracker]: Goal Reached.
```

In RViz, the `/global_plan` path should appear from the robot's current position to the goal, and the robot should move smoothly along it — no spinning in place, no false early stops.

## 7. If something's wrong — quick triage

| Symptom | Likely cause | Check |
|---|---|---|
| Planner logs "no path currently exists to the goal" | Goal or robot is inside inflated/obstacle space, or inflation radius is too big for a narrow corridor | Lower `inflation_radius` param (e.g. `0.15` instead of `0.25`) if your maze corridors are tight |
| Planner logs "Start or goal falls inside an obstacle/inflation zone" | Goal placed too close to a wall | Click further from walls in RViz, or lower `inflation_radius` |
| Nothing happens at all, no logs after sending goal | `/goal_pose` topic name/type mismatch | `ros2 topic info /goal_pose` — confirm type is `geometry_msgs/msg/PoseStamped` and that `dstar_planner` shows up as a subscriber |
| "TF lookup map->base_footprint failed" spam | SLAM/localization not running, or wrong frame name | Recheck step 0's `tf2_echo` test; pass correct `robot_base_frame` param if needed |
| Robot doesn't move at all, but no errors | `/cmd_vel` isn't reaching the robot | `ros2 topic echo /cmd_vel` while it should be moving — if you see messages but the robot doesn't move, check `ros2 topic list` for whether Gazebo expects a *namespaced* topic like `/turtlebot3/cmd_vel` instead; if so add a remap in the launch file |
| Robot moves the wrong way / spins on the spot again | Check `ros2 topic hz /global_plan` — if the path is being republished constantly with wildly different shapes even with a static map, something upstream (SLAM still converging, or a different planner accidentally also running) is fighting with this one | Make sure only one planner is publishing to `/global_plan` (`ros2 topic info /global_plan` shows publisher count) |
| Robot overshoots/undershoots doorways | Lookahead too large/small for corridor width | Tune `lookahead_distance` param, e.g. `0.15` for very tight mazes |

## 8. Useful commands to keep in your back pocket

```bash
ros2 node list                       # confirm both nodes are up
ros2 topic hz /map                   # how often SLAM is updating the map
ros2 topic hz /global_plan           # how often the planner is replanning
ros2 param get /dstar_lite_planner_node inflation_radius
ros2 param set /dstar_lite_planner_node inflation_radius 0.15   # live-tune without restarting
ros2 run rqt_tf_tree rqt_tf_tree     # visualize the whole TF tree if something's confusing
```

## 9. Parameters you may want to hand-tune on the day

All exposed via the launch file or `ros2 run ... --ros-args -p name:=value`:

**Planner** (`dstar_planner`): `inflation_radius`, `treat_unknown_as_lethal`, `replan_period`, `goal_tolerance`, `map_frame`, `robot_base_frame`.

**Tracker** (`dstar_tracker`): `lookahead_distance`, `search_window`, `goal_tolerance`, `goal_slowdown_radius`, `map_frame`, `robot_base_frame`.

Start with the defaults; only change `inflation_radius` and `lookahead_distance` if the maze is noticeably tighter or looser than what we tested against.
