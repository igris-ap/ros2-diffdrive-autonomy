# diffbot_ws: diff-drive autonomy stack (ROS 2 Humble, C++)

[![CI](https://github.com/igris-ap/ros2-diffdrive-autonomy/actions/workflows/ci.yml/badge.svg)](https://github.com/igris-ap/ros2-diffdrive-autonomy/actions/workflows/ci.yml)

| Package | What it is |
|---|---|
| `diffbot_description` | URDF (xacro), Gazebo Classic world, launch, RViz config |
| `diffbot_estimation` | Pure C++ diff-drive model + EKF (Eigen), GTests, ROS 2 `ekf_node`, evaluation script |
| `diffbot_navigation` | slam_toolbox mapping, saved map, A* planner + pure-pursuit controller (pure C++ + GTests), `planner_node`, `controller_node` |

## Build, test, run
```bash
cd ~/getjob/robotics/diffbot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
colcon test && colcon test-result --verbose   # ~4 min: includes the end-to-end sim test
colcon test --packages-select diffbot_navigation --ctest-args -E launch   # unit tests only, seconds
# CI (GitHub Actions) builds and runs the unit tests on every push; the sim test is local-only.

source install/setup.bash
ros2 launch diffbot_description sim.launch.py              # Gazebo + RViz
ros2 launch diffbot_description sim.launch.py gui:=false rviz:=false   # headless

# second terminal: drive it
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# or: drive a scripted figure-8 and score wheel odom vs EKF against ground truth
ros2 run diffbot_estimation evaluate.py --ros-args -p use_sim_time:=true -p laps:=2
```

## Topics and frames
| Topic | Type | Source | Notes |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | you / teleop | input |
| `/odom` | `nav_msgs/Odometry` | diff_drive plugin, 50 Hz | **encoder** odometry, drifts with wheel slip |
| `/imu` | `sensor_msgs/Imu` | IMU plugin, 100 Hz | noisy gyro with bias |
| `/scan` | `sensor_msgs/LaserScan` | ray sensor, 10 Hz | 360 deg, 0.12–8 m |
| `/ekf/odom` | `nav_msgs/Odometry` | `ekf_node` | fused estimate + covariance |
| `/ground_truth` | `nav_msgs/Odometry` | p3d plugin, 50 Hz | true pose in `world`. For evaluation only, never feed to the filter |

TF tree: `odom → base_footprint → base_link → {left_wheel, right_wheel, caster, imu_link, lidar_link}`
(`odom → base_footprint` comes from `ekf_node`; the diff-drive plugin's TF is disabled.)

## EKF (Phase 2)
State `[x, y, θ, v, ω]`, constant-velocity process model with acceleration noise.
- **Predict**: exact-arc motion model from `diff_drive_model` (Phase 1).
- **Update, wheels**: `/joint_states` wheel speeds → `(v, ω)` via forward kinematics.
- **Update, gyro**: `/imu` `angular_velocity.z` → `ω`.

Result, one figure-8 lap (0.4 m/s, 1 m loops, ~31 s sim time):

| estimate | pos RMSE | final pos err | final yaw err |
|---|---|---|---|
| wheel odom | 0.669 m | 0.571 m | 16.0° |
| EKF (wheels + gyro) | 0.024 m | 0.052 m | −1.4° |

(Single run; wheel-odom error varies run to run, so quote a range after a few `laps:=3` runs.)

![EKF evaluation](docs/ekf_eval.png)

Tuning lives in `diffbot_estimation/config/ekf.yaml`. The key knob is
`encoder_w_std / gyro_std`: the larger it is, the more heading comes from the gyro.

Deliberate choices:
- Only the gyro rate is used from the IMU. Gazebo's IMU `orientation` is the simulator's
  true orientation, far better than a real IMU's yaw. Fusing it would make the EKF look
  perfect for the wrong reason.
- Wheel speeds come from `/joint_states`, not the plugin's `/odom`, so the EKF and the
  raw-odom baseline are independent.
- Covariance update uses the Joseph form, so P stays symmetric positive-definite
  (covered by a 5000-step GTest).
- Not modelled yet: gyro bias as a state (sim bias is tiny), out-of-order message
  buffering (old messages are fused without re-predicting).

## Mapping (Phase 3)
```bash
ros2 launch diffbot_navigation mapping.launch.py           # sim + EKF + slam_toolbox + RViz
ros2 run diffbot_navigation mapping_tour.py --ros-args -p use_sim_time:=true   # or drive with teleop
ros2 run nav2_map_server map_saver_cli -f src/diffbot_navigation/maps/room --ros-args -p use_sim_time:=true
```
TF: `map → odom` (slam_toolbox, corrects long-term drift, may jump) → `base_footprint`
(EKF, smooth, never jumps) → robot links. This is the REP-105 split.

`config/slam_toolbox.yaml` is slam_toolbox's online-async defaults with two changes:
`max_laser_range: 8.0` (matches the lidar) and `map_update_interval: 2.0`.

Saved map `maps/room.{pgm,yaml}`, scored against the true `room.world` geometry:
100% of occupied cells within 10 cm of a real surface; wall faces within 1.5–3.5 cm;
all four obstacles present. The NE corner behind `box_2` is unexplored (not on the tour route).
Final SLAM correction `map → odom` was 3 cm / 0.2°, i.e. the EKF had almost no drift to fix.

![SLAM map vs ground truth](docs/map_overlay.png)

## Planning (Phase 4)
```bash
ros2 launch diffbot_navigation navigation.launch.py   # mapping stack + planner_node + RViz
# In RViz: "2D Goal Pose" -> green /plan; translucent layer = inflated /planner/costmap
```
- **Inflation**: every obstacle (and unknown cell) is grown by 0.45 m = robot radius 0.35 m
  (rear chassis corner is 0.335 m from `base_link`) + 0.10 m margin. The robot is then
  planned as a point.
- **A\***: 8-connected, octile-distance heuristic (admissible, so paths are optimal),
  no diagonal corner-cutting. Plans this room in ~1 ms.
- `planner_node` logs why a goal fails: outside the map, in an obstacle / inflation /
  unknown space, or unreachable.

Tests: 10 unit tests, including A* == Dijkstra cost on 50 random grids (fails if the
heuristic overestimates; checked by mutation), plus 4 integration tests that plan on
`maps/room.pgm` and check every path cell against the true `room.world` geometry.

Live run (after the mapping tour): two goals planned, two correctly rejected.

| goal | length | straight line | min clearance to real obstacles |
|---|---|---|---|
| east, behind partition | 4.85 m | 3.47 m | 0.42 m |
| south-west | 4.24 m | 3.79 m | 0.48 m |

Clearance can dip slightly under 0.45 m because the map's walls are within a cell or so
of the true ones; it stays above the 0.335 m robot radius.

![A* plans](docs/astar_plans.png)

Known limitations:
- Paths hug the inflation boundary (binary costmap, no cost gradient near obstacles).
- 8-connected paths have grid-shaped kinks; any equal-length variant is "optimal".
  The pure-pursuit lookahead smooths these when following (see Phase 5).
- Plans only in explored space on the live SLAM map; there is no localization against a
  previously saved map yet.
- If the robot itself is inside an inflation zone (e.g. pushed near a wall), planning
  fails with "start is in ... inflation zone" rather than escaping.

## Path following (Phase 5)
`navigation.launch.py` now also runs `controller_node`: click **2D Goal Pose** in RViz and the
robot plans and drives there. The orange dot is the lookahead point.

Pure pursuit (`pure_pursuit.{hpp,cpp}`, pure C++):
- Steer at the path point one lookahead (0.3 m) ahead: curvature `k = 2·y / d²` in the robot frame.
- Turn in place when that point is > 60° off the heading (a diff drive can; a car can't).
- Respect `max_w` by slowing down, which keeps the arc's curvature instead of distorting it.
- Slow down near the goal; latch "goal reached" so it doesn't creep around the tolerance edge.
- Progress along the path only moves forward and stops scanning once points get farther away,
  so a path that bends back on itself can't make the target jump to the return leg.
- `controller_node` stops if the `map → base_footprint` pose is older than 0.5 s, and sends
  nothing when it has no path (teleop keeps working).

Tests: 12 GTests, including closed-loop runs against simulated diff-drive kinematics
(L-shape, starting backwards, U-turn, starting off the path). Mutation-checked: flipping the
curvature sign, disabling turn-in-place, removing the `max_w` limit and removing the
forward-only scan stop each fail at least one test.

Live closed loop (after the mapping tour), scored against **ground truth**:

| goal | time | true final error | max distance from plan | min clearance (robot centre) |
|---|---|---|---|---|
| east, behind partition | 22.4 s | 0.11 m | 0.09 m | 0.40 m |
| south-west | 35.0 s | 0.09 m | 0.11 m | 0.43 m |
| home | 21.3 s | 0.12 m | 0.07 m | 0.42 m |

Robot radius is 0.335 m, so closest approach left ≥ 6.8 cm. Final error slightly over the
0.10 m tolerance is expected: tolerance is checked against the plan's last cell centre
(up to 3.5 cm from the clicked goal) in the SLAM map frame (a few cm from the world frame).

![Closed-loop drive](docs/closed_loop_drive.png)

Known limitations:
- No obstacle avoidance while driving: the controller trusts the plan. Anything that appears
  after planning (or isn't in the map) will be hit. Next step would be a local planner (DWA)
  or at least a lidar-based emergency stop.
- Final heading isn't controlled, only position.
- Corner-cutting is bounded by the small lookahead, not guaranteed: with a larger lookahead
  or tighter inflation the robot would clip the partition end.

## End-to-end test (Phase 6)
`diffbot_navigation/test/test_navigation_launch.py` (launch_testing, runs under `colcon test`)
starts the whole stack headless (Gazebo, EKF, slam_toolbox, planner, controller) and checks
behaviour against Gazebo **ground truth**, not the robot's own estimate:

| Test | Passes when |
|---|---|
| stack comes up | `/ground_truth` and `/planner/costmap` appear within 60 s |
| mapping tour | `mapping_tour.py` finishes (the room has to be mapped before goals are plannable) |
| rejects goal too close to wall | a goal 0.2 m from a wall, mapped free but inside the 0.45 m inflation, gets no plan and no motion |
| drives around partition | plan is >= 0.5 m longer than the straight line; robot settles < 0.20 m from goal |
| drives to southwest / returns home | robot settles < 0.20 m from goal |

Every drive also asserts the robot centre stayed more than its radius (0.335 m) from every
real obstacle, and that it started > 1 m from the goal, so a drive can't pass without moving.

Mutation check: with `inflation_radius` set to 0.05 m, the reject test fails, and the robot
hits the partition corner and stalls at (1.24, -0.54). With 0.45 m: 6/6 pass, ~175 s.

Design notes:
- Isolation: the test sets `ROS_DOMAIN_ID=87` and `GAZEBO_MASTER_URI=http://localhost:11387`,
  so a sim open on your desktop doesn't cross-talk with the one under test.
- The drives run in sequence on one map, so one fault can fail the later tests too: read the
  first failure first. Resetting the robot between tests would invalidate the SLAM map.
- Right after launch the map covers only ~1 m around the robot. 360 rays at 1 deg leave gaps
  in a 5 cm grid farther out, and slam_toolbox only adds a scan after the robot has driven
  some distance (turning in place adds none). Goals sent before mapping are rejected as
  unknown space. That is correct behaviour, not a bug.

## Troubleshooting
- `X Error ... X_GLXCreateContext` / `nvidia-smi: Driver/library version mismatch`:
  the NVIDIA driver was updated without a reboot. Reboot, or run with software GL:
  `__GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ...`
- Map has a doubled/rotated copy of the room, `TF_OLD_DATA` warnings, or `ros2 node list`
  shows duplicate nodes: nodes from a previous run are still alive and publishing stale TF.
  Check with `ps aux | grep -E "ekf_node|slam_toolbox|robot_state_pub"` and kill them.
  Ctrl-C in a terminal stops a launch cleanly; it's scripts that start `ros2 launch ... &`
  that leak, because non-interactive bash runs background jobs with SIGINT ignored.
  Stop those with `kill -TERM` (or start them with `setsid` and kill the process group).

## License
MIT, see [LICENSE](LICENSE).
