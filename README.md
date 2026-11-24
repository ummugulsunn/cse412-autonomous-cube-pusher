# Autonomous Cube Pusher — ROS 2 Jazzy · Gazebo Harmonic · SLAM Toolbox · Nav2

A differential-drive robot with a fixed funnel pusher maps a 6 m × 4 m arena with
**SLAM Toolbox**, localises with **AMCL**, navigates with **Nav2**, finds three coloured
cubes with its **camera**, and pushes each one into the target zone of the same colour,
fully autonomously.

It was built for the *Autonomous Object-Pushing Challenge* of the CSE412 Robotics course
at Istanbul Health and Technology University (Fall 2026). It is shared as a complete,
working reference for anyone learning ROS 2 navigation and mobile manipulation in simulation.

<p align="center">
  <img src="report/figures/fig_gazebo_final.png" width="48%" alt="Gazebo: all cubes delivered">
  <img src="report/data/fig_trajectory.png" width="48%" alt="Ground-truth trajectories">
</p>

## Results

Three recorded runs, fully autonomous, compared with Gazebo ground truth:

| Metric | Result |
|---|---|
| Cubes delivered | **9 / 9** (3 / 3 in every run) |
| Mission time | **204.6 ± 4.3 s** of the 480 s limit |
| AMCL localisation error | RMSE ≈ 4 cm, max 9.8 cm |
| Camera cube-position error | mean 4–6 cm |
| Map accuracy | mean 1.6 cm from the true walls |

The full technical report, with architecture, parameters, equations and the problems we
solved along the way, is in [`report/report.pdf`](report/report.pdf); the presentation slides are in [`report/presentation.pdf`](report/presentation.pdf).

## What is inside

```
cse412_ws/src/cube_pusher/   the ROS 2 package (see its README for details)
  urdf/  worlds/  config/  maps/  launch/  rviz/  cube_pusher/*.py
report/                      technical report (Typst source + PDF), slides, figures, data, eval tools
scripts/setup_ros2_jazzy.sh  one-shot installer for ROS 2 Jazzy + Gazebo Harmonic on Ubuntu 24.04
```

Some techniques that may be useful in other projects:

- **Cubes below the LiDAR plane go into the Nav2 costmaps** through a dynamic
  `KeepoutFilter` mask. The cube being pushed gets a high but non-lethal cost, so the
  controller can still drive right up to it.
- **Camera-to-map projection** of a blob's bottom edge onto the ground plane, with
  occlusion and size-consistency checks.
- **Closed-loop pushing** with a pure-pursuit law along straight push segments,
  re-detecting the cube after every segment.
- **A ground-truth referee and evaluation recorder**, so results are measured, not eyeballed.

## Quick start

Requires Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic (`scripts/setup_ros2_jazzy.sh`
installs everything).

```bash
mkdir -p ~/cse412_ws && cp -r cse412_ws/src ~/cse412_ws/
cd ~/cse412_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install && source install/setup.bash

ros2 launch cube_pusher navigation.launch.py     # Gazebo + RViz + Nav2 (saved map included)
ros2 launch cube_pusher mission.launch.py        # in a second terminal: autonomous run
```

Mapping from scratch: `ros2 launch cube_pusher mapping.launch.py explore:=true`. The package
README covers mapping, every launch file and the topic list.

## Tested with

Ubuntu 24.04.5 (arm64, UTM on Apple silicon), ROS 2 Jazzy, Gazebo Sim 8.15, SLAM Toolbox 2.8.5,
Nav2 1.3.14. The exact package versions are in [`cse412_ws/versions.txt`](cse412_ws/versions.txt).

## License

[MIT](LICENSE). If this helps your own project, a star or a mention is appreciated.
