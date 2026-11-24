# cube_pusher: CSE412 Autonomous Object-Pushing Challenge

A differential-drive robot maps the fixed 6 m × 4 m arena with SLAM Toolbox. It then
localises on the saved map with AMCL and pushes the red, green and blue cubes into the
matching target zones autonomously. It uses Nav2 for navigation and the camera for
detecting the cubes.

## Software stack (one complete stack, no mixing)

| Component | Exact version used |
|---|---|
| Ubuntu | 24.04.5 LTS (Noble), arm64 VM (UTM on Apple silicon) |
| ROS 2 | Jazzy Jalisco, `ros-jazzy-desktop` 0.11.0, `rclpy` 7.1.13 |
| Gazebo | Harmonic, Gazebo Sim 8.15.0 (`ros-jazzy-gz-sim-vendor` 0.0.13) |
| ros_gz | `ros-jazzy-ros-gz-sim` / `ros-jazzy-ros-gz-bridge` 1.0.25 |
| SLAM Toolbox | `ros-jazzy-slam-toolbox` 2.8.5 |
| Nav2 | `ros-jazzy-navigation2` 1.3.14 (AMCL, NavFn, Regulated Pure Pursuit 1.3.14) |
| OpenCV / cv_bridge | `python3-opencv` 4.6.0, `ros-jazzy-cv-bridge` 4.1.0 |
| Xacro / robot_state_publisher | 2.1.1 / 3.3.4 |

The full list of ROS package versions is in `versions.txt` (workspace root), generated with
`dpkg -l | grep ros-jazzy`.

## Package structure

```
cube_pusher/
├── urdf/robot.urdf.xacro      robot: chassis 0.40×0.30×0.20, wheels Ø0.10 @ 0.30, caster,
│                              fixed funnel pusher, 2D LiDAR @ 0.25 m, RGB camera, DiffDrive
├── worlds/arena.sdf           fixed arena: walls, inner walls, cubes, target zones
├── config/
│   ├── bridge.yaml            ros_gz_bridge topics
│   ├── slam_toolbox.yaml      SLAM Toolbox (online async mapping)
│   ├── nav2_params.yaml       AMCL, NavFn planner, Regulated Pure Pursuit, costmaps + keepout filter
│   └── mission.yaml           push plan (waypoints), speeds, tolerances
├── maps/arena.{yaml,pgm}      saved SLAM map, map frame = arena frame
├── launch/
│   ├── sim.launch.py          Gazebo + robot + bridge
│   ├── mapping.launch.py      sim + SLAM Toolbox + its lifecycle manager (+ scripted explorer)
│   ├── navigation.launch.py   sim + map_server + AMCL + Nav2 + colour detector
│   └── mission.launch.py      timed autonomous mission + referee
├── cube_pusher/
│   ├── color_detector.py      HSV detection → ground-plane projection → cube position (map)
│   ├── mission.py             state machine: navigate → perceive → approach → push → verify
│   ├── map_explorer.py        scripted odometry route for mapping
│   ├── fix_map_origin.py      shifts the saved map so map frame == arena frame
│   └── delivery_judge.py      referee: reads Gazebo ground truth via `gz topic` (evaluation only)
└── rviz/cube_pusher.rviz
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/cse412_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
```

## 1. Mapping (before the mission timer)

```bash
ros2 launch cube_pusher mapping.launch.py explore:=true      # or explore:=false + teleop:
# ros2 run teleop_twist_keyboard teleop_twist_keyboard
# when the route is finished:
ros2 run nav2_map_server map_saver_cli -f ~/cse412_ws/src/cube_pusher/maps/arena
ros2 run cube_pusher fix_map_origin ~/cse412_ws/src/cube_pusher/maps/arena.yaml
```

The arena centre is the origin of the map frame (+X right, +Y up). SLAM Toolbox starts the
map at the robot's start pose (-2.4, -1.4), and `fix_map_origin` shifts the map by that
offset.

## 2. Localisation + navigation (before the mission timer)

```bash
ros2 launch cube_pusher navigation.launch.py          # gui:=false for headless Gazebo
```

AMCL starts at the official start pose (-2.4, -1.4, yaw 0).

## 3. Timed autonomous mission

```bash
ros2 launch cube_pusher mission.launch.py
```

After this command no manual input is given. The mission prints its state with the time
since start, and the referee prints `JUDGE: <colour> delivered at <t>s`.

## How it works

* **Cubes are invisible to the LiDAR.** They are 0.18 m tall and the scan plane is at
  0.25 m, so the map only contains walls. The mission node therefore publishes a dynamic
  *keepout mask* (`nav2_costmap_2d::KeepoutFilter`) with its current cube estimates, and
  Nav2 plans around cubes that must not be disturbed.
* **Pushing.** Each cube follows straight segments (`mission.yaml`).
  1. For each segment the robot navigates with Nav2 to a pre-push pose behind the cube.
  2. It refines the cube position with the camera.
  3. It follows the push line with a pure-pursuit law at 0.12 m/s until the funnel
     touches the cube, then pushes at 0.20 m/s and slows to 0.08 m/s near the end.
  4. It backs off and re-detects the cube, retrying if the cube drifted.

  The funnel-shaped fixed pusher keeps the cube centred.
* **Push plan.**
  * Green goes straight through both wall gaps.
  * Red and blue go diagonally to the first gap, straight through both gaps, then
    diagonally into the target.

  Every pre-push pose, push sweep and back-off was checked offline against the walls for
  the full footprint.
* **Perception.**
  1. HSV thresholds isolate each cube. The target zones are pastel, below the saturation
     threshold.
  2. The ray through the bottom-centre pixel of the blob is intersected with the ground
     plane using TF (map → camera_optical_link).
  3. The point is moved half a cube further along the ray.
  4. A detection is rejected if the blob touches the image border, if another cube lies
     directly below it (its bottom edge is hidden), or if it is wider than the cube can
     appear at the estimated distance.

## Evaluation

`delivery_judge` (started by `mission.launch.py`) prints `JUDGE: <colour> delivered at <t>s`
from Gazebo ground truth. The report's quantitative results were produced with the scripts
in `report/tools/` (`batch.sh` runs N headless missions with `recorder.py`; `analyze.py`
computes the metrics and figures).

## Main topics

| Topic | Type | Producer → consumer |
|---|---|---|
| `/scan` | LaserScan | Gazebo → SLAM Toolbox, AMCL, costmaps |
| `/odom`, `/tf` | Odometry, TF | Gazebo DiffDrive → all |
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | Gazebo → color_detector |
| `/cube_detections/<colour>` | PointStamped | color_detector → mission |
| `/cube_keepout_mask`, `/cube_keepout_info` | OccupancyGrid, CostmapFilterInfo | mission → costmaps |
| `navigate_to_pose` | action | mission → bt_navigator |
| `/cmd_vel` | Twist | controller_server / mission → Gazebo |
| `/mission/status`, `/mission/markers` | String, MarkerArray | mission → RViz, judge |

## References

* ROS 2 Jazzy documentation, https://docs.ros.org/en/jazzy/
* Gazebo Harmonic, https://gazebosim.org/docs/harmonic/
* SLAM Toolbox, S. Macenski, https://github.com/SteveMacenski/slam_toolbox
* Nav2, https://docs.nav2.org/, including the Keepout Filter and Regulated Pure Pursuit tutorials.
