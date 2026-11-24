// CSE412 / BYM412 Robotics — Term project technical report
// Build:  typst compile main.typ report.pdf
#let M = json("data/metrics.json")
// Submission build adds the teammate:  typst compile --input mate="Name Surname" --input mate_id="2306xxxxx" --input mate_role="..." main.typ report_submission.pdf
#let mate = sys.inputs.at("mate", default: none)
#let mate_id = sys.inputs.at("mate_id", default: "")
#let mate_role = sys.inputs.at("mate_role", default: "")
#let R = M.at("runs")
#let fmt(x, d: 1) = {
  let v = calc.round(x, digits: d)
  let t = str(v)
  if d > 0 and not t.contains(".") { t += "." + "0" * d }
  t
}
#let cm(x, d: 1) = fmt(x * 100, d: d)
#let mean(a) = a.sum() / a.len()
#let sd(a) = { let m = mean(a); calc.sqrt(a.map(x => (x - m) * (x - m)).sum() / calc.max(a.len() - 1, 1)) }
#let todo(body) = text(fill: rgb("#c0392b"), weight: "bold")[#body]

#let accent = rgb("#1f4e79")
#set document(title: "Autonomous Object-Pushing Challenge — Technical Report", author: "Ümmügülsün Türkmen")
#set text(font: "Charter", size: 10.5pt, lang: "en")
#show math.equation: set text(font: "New Computer Modern Math")
#set par(justify: true, leading: 0.62em, spacing: 0.9em)
#set heading(numbering: "1.1")
#show heading: set text(font: "Helvetica Neue", fill: accent)
#show heading.where(level: 1): it => { v(0.6em); text(size: 14pt, it); v(0.15em) }
#show heading.where(level: 2): it => { v(0.3em); text(size: 11.5pt, it) }
#show heading.where(level: 3): set text(size: 10.5pt)
#set math.equation(numbering: "(1)")
#show figure.caption: set text(size: 9pt)
#show figure.caption: it => [#text(weight: "bold", fill: accent)[#it.supplement #context it.counter.display(it.numbering).] #it.body]
#show figure.where(kind: table): set figure.caption(position: top)
#show raw: set text(font: "Menlo", size: 8.2pt)
#show raw.where(block: true): set text(size: 7.4pt)
#show raw.where(block: true): it => block(fill: luma(246), stroke: 0.5pt + luma(215), inset: 7pt, radius: 3pt, width: 100%, it)
#set table(stroke: (x, y) => (top: if y <= 1 { 0.8pt } else { 0.3pt + luma(200) }, bottom: 0.8pt), inset: (x: 5pt, y: 4pt))
#show table.cell.where(y: 0): set text(weight: "bold", size: 9pt)
#show table: set text(size: 9pt)
#show link: set text(fill: accent)

// ------------------------------------------------------------------ title page
#page(paper: "a4", margin: (x: 2.5cm, y: 2.5cm), numbering: none)[
  #set par(justify: false)
  #set text(font: "Helvetica Neue", hyphenate: false)
  #align(center)[
    #v(1.2cm)
    #image("figures/istun_logo.png", width: 5.2cm)
    #v(1.6cm)
    #text(size: 13pt, weight: "bold")[ISTANBUL HEALTH AND TECHNOLOGY UNIVERSITY]
    #v(0.35cm)
    #text(size: 11pt, weight: "bold")[Faculty of Engineering and Natural Sciences]
    #v(0.2cm)
    #text(size: 11pt, weight: "bold")[Department of Computer Engineering]
    #v(1.3cm)
    #text(size: 12pt, weight: "bold")[CSE412 / BYM412 Robotics · Term Project Report]
    #v(1.0cm)
    #text(size: 11pt)[*Project Title:* Autonomous Object-Pushing Challenge]
    #v(0.2cm)
    #text(size: 10pt, style: "italic", fill: luma(70))[SLAM, Nav2 navigation and camera-guided cube pushing in Gazebo Harmonic]
    #v(1.2cm)
    #text(size: 11pt, weight: "bold")[#if mate == none [Prepared by:] else [Group Members:]]
    #v(0.3cm)
    #text(size: 11pt)[ÜMMÜGÜLSÜN TÜRKMEN 230611056]
    #if mate != none { v(0.15cm); text(size: 11pt, upper(mate) + " " + mate_id) }
    #v(1.3cm)
    #text(size: 11pt)[*Instructor:* Dr. Öğr. Üyesi Abdurrahman Bayrak]
    #v(0.2cm)
    #text(size: 11pt)[Fall Semester 2026–2027 · 6 December 2026]
  ]
]

#page(paper: "a4", margin: (x: 2.2cm, y: 2.6cm), numbering: none)[
  #v(2cm)
  #align(center, text(font: "Helvetica Neue", size: 14pt, weight: "bold", fill: accent)[Abstract])
  #v(0.6cm)
  We present a complete ROS 2 Jazzy / Gazebo Harmonic solution to the course's autonomous
    object-pushing challenge. A 0.40 × 0.30 m differential-drive robot with a fixed funnel pusher,
    a 2D LiDAR and an RGB camera first maps the 6 × 4 m arena with SLAM Toolbox, then localises on
    the saved map with AMCL and navigates with Nav2. A camera detector estimates the cube positions
    by ground-plane projection, and a mission state machine pushes each cube along planned
    straight segments into the target zone of the same colour. Cubes are below the LiDAR plane, so
    they are injected into the Nav2 costmaps through a dynamic Keepout Filter mask. In #R.len()
    recorded, fully autonomous runs, all three cubes were delivered every time (#R.map(r => r.delivered).sum()/#(3 * R.len()))
    in #fmt(mean(R.map(r => r.mission_time))) ± #fmt(sd(R.map(r => r.mission_time))) s of the 480 s limit. The
    ground-truth localisation error stayed below #cm(calc.max(..R.map(r => r.loc_max_m)), d: 0) cm. The report documents
    the design, the configuration, quantitative results against Gazebo ground truth, and the
    six problems found during integration together with their fixes.
  #v(0.8cm)
  #text(font: "Helvetica Neue", size: 9.5pt)[*Keywords:* ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox, Nav2, AMCL, Keepout Filter, colour detection, non-prehensile pushing, differential-drive robot.]
]

#set page(paper: "a4", margin: (x: 2.2cm, top: 2.3cm, bottom: 2.3cm), numbering: "1",
  header: context { if counter(page).get().first() > 2 [#set text(font: "Helvetica Neue", size: 8pt, fill: luma(110)); CSE412 Term Project — Autonomous Object-Pushing Challenge #h(1fr) Technical Report] },
  footer: context [#set text(font: "Helvetica Neue", size: 8pt, fill: luma(110)); #h(1fr) #counter(page).display("1") #h(1fr)])
#counter(page).update(1)

#{
  set par(leading: 0.42em, spacing: 0.45em)
  set text(size: 9.2pt)
  show outline.entry.where(level: 1): set text(weight: "bold")
  outline(title: [Contents], indent: auto, depth: 2)
}
#pagebreak()

// ================================================================== 1
= Introduction

== Problem definition
The challenge requires a mobile robot in Gazebo that (i) builds a 2D occupancy map of a fixed
6 m × 4 m arena with SLAM Toolbox, (ii) localises on the saved map and navigates with Nav2, and
(iii) during an 8-minute fully autonomous run detects a red, a green and a blue cube
(0.18 m) with its camera and pushes each of them with a fixed, passive pusher completely into the
0.6 m × 0.6 m target zone of the same colour. No manual input is allowed after the mission timer
starts, and only a cube that lies fully inside its correct zone scores.

== Objectives
+ Deliver all three cubes in one autonomous run, with a large margin to the time limit.
+ Make the result *reproducible*: the same launch files give the same outcome run after run.
+ Never disturb a cube other than the one currently being pushed.
+ Validate every subsystem — mapping, localisation, perception, delivery — quantitatively
  against the simulator's ground truth, not only visually.

== Requirements
@tab:req lists the requirements of the project brief and where each is met.

#figure(caption: [Requirements of the brief and their implementation.],
  table(columns: (auto, 1.1fr, 1.4fr), align: (center, left, left),
    table.header([ID], [Requirement], [Implementation (section)]),
    [R1], [One consistent software stack], [Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (§8)],
    [R2], [URDF/Xacro robot: 0.40×0.30×0.20 m, Ø0.10 m wheels, 0.30 m track, ≤ 0.8 m/s, ≤ 1.5 rad/s], [`robot.urdf.xacro`, gz DiffDrive limits (§3.2)],
    [R3], [2D LiDAR at 0.25 m, RGB camera, wheel odometry], [gpu_lidar, camera and DiffDrive plugins (§3.4)],
    [R4], [Fixed passive pusher, no manipulator], [rigid funnel pusher on the chassis (§3.5)],
    [R5], [SLAM Toolbox map, saved before the run], [`mapping.launch.py`, `maps/arena.yaml` (§4)],
    [R6], [Localisation and goal navigation with Nav2], [AMCL, NavFn, Regulated Pure Pursuit (§5)],
    [R7], [Camera-based colour and position detection], [`color_detector.py` (§6.1)],
    [R8], [8-min autonomous mission, full delivery], [`mission.py` state machine, referee (§6, §7)],
  )) <tab:req>

#if mate == none [== Contribution] else [== Team and division of work]
@tab:team summarises who did what in the project.

#figure(caption: if mate == none [Work carried out in the project.] else [Contribution of each team member.],
  table(columns: (auto, 1fr), align: left,
    table.header([Member], [Contribution]),
    [Ümmügülsün Türkmen \ 230611056], [System architecture; robot URDF/Xacro and Gazebo world; SLAM Toolbox and Nav2 configuration; colour detector; mission state machine and push planning; evaluation tooling; VM set-up, integration testing and debugging; technical report.],
    ..if mate != none { ([#mate \ #mate_id], [#mate_role]) } else { () },
  )) <tab:team>

// ================================================================== 2
= ROS 2 System Architecture

== Overview
The software is one ament_python package, `cube_pusher`, that builds on standard ROS 2 packages
(`ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `slam_toolbox`, Nav2). @fig:arch shows
the nodes and the data flow during the timed mission. Sensing runs from left to right; the two
actuation paths end at the Gazebo DiffDrive plugin on the right. Nav2's controller drives the
robot during navigation; the mission node itself drives it during the short, straight push
segments.

#figure(placement: auto, image("figures/arch.svg", width: 88%), caption: [Node graph and data flow during the autonomous mission. Dotted: evaluation only.]) <fig:arch>

== Node responsibilities
@tab:nodes lists every node with its role and its main inputs and outputs.

#figure(caption: [Nodes, their role, inputs and outputs.],
  table(columns: (auto, 1.25fr, 1fr, 1fr), align: left,
    table.header([Node], [Role], [Subscribes / uses], [Publishes / provides]),
    [`ros_gz_bridge`], [Bridges Gazebo transport and ROS 2 topics (`config/bridge.yaml`)], [gz topics, `/cmd_vel`], [`/clock`, `/scan`, `/odom`, `/tf`, `/joint_states`, camera],
    [`robot_state_publisher`], [Static robot TF tree from the Xacro], [`/joint_states`], [`/tf`, `/tf_static`],
    [`slam_toolbox`#super[m]], [Online asynchronous SLAM], [`/scan`, TF], [`/map`, TF `map→odom`],
    [`map_server`], [Serves the saved map], [`arena.yaml`], [`/map`],
    [`amcl`], [Particle-filter localisation], [`/scan`, `/map`, TF], [TF `map→odom`],
    [`planner_server`], [Global path (NavFn) on the global costmap], [`/map`, `/scan`, keepout mask], [path],
    [`controller_server`], [Path tracking (Regulated Pure Pursuit)], [path, local costmap], [`/cmd_vel`],
    [`behavior_server`], [Recovery behaviours (spin, back-up, wait)], [costmaps], [`/cmd_vel`],
    [`bt_navigator`], [Behaviour tree for `navigate_to_pose`], [action goal], [action result],
    [`color_detector`], [Cube detection and map position], [camera, TF], [`/cube_detections/<c>`, debug image],
    [`mission`], [Autonomous state machine], [detections, TF], [Nav2 goals, keepout mask, `/cmd_vel`, status],
    [`delivery_judge`#super[e]], [Referee: times full deliveries], [Gazebo ground truth, status], [`/judge/result`],
    [`map_explorer`#super[m]], [Scripted mapping route], [`/odom`, `/scan`], [`/cmd_vel`],
  )) <tab:nodes>
#text(size: 8.5pt)[#super[m] mapping phase only. #super[e] evaluation only — the robot never uses ground truth.]

== Interfaces
The communication patterns follow the course's guidance: continuous data as *topics*,
long-running goals with feedback as an *action*, and configuration and life-cycle control as
*services/parameters*. @tab:if lists the main interfaces.

#figure(caption: [Main interfaces.],
  table(columns: (auto, auto, auto, 1fr), align: left,
    table.header([Name], [Kind], [Type], [Producer → consumer]),
    [`/scan`], [topic], [`sensor_msgs/LaserScan`], [Gazebo → SLAM, AMCL, costmaps],
    [`/odom`, `/tf`], [topic], [`Odometry`, `TFMessage`], [Gazebo DiffDrive → all],
    [`/camera/image_raw`, `…/camera_info`], [topic], [`Image`, `CameraInfo`], [Gazebo → color_detector],
    [`/cube_detections/<c>`], [topic], [`geometry_msgs/PointStamped`], [color_detector → mission],
    [`/cube_keepout_mask`, `…_info`], [topic], [`OccupancyGrid`, `CostmapFilterInfo`], [mission → both costmaps],
    [`/cmd_vel`], [topic], [`geometry_msgs/Twist`], [controller_server / mission → Gazebo],
    [`/mission/status`], [topic], [`std_msgs/String`], [mission → referee, RViz],
    [`navigate_to_pose`], [action], [`nav2_msgs/NavigateToPose`], [mission → bt_navigator],
    [`…/change_state`], [service], [`lifecycle_msgs/ChangeState`], [lifecycle managers → Nav2, SLAM],
  )) <tab:if>

== TF frames
@fig:tf shows the TF tree. `odom → base_footprint` comes from the DiffDrive plugin;
`map → odom` comes from SLAM Toolbox during mapping and from AMCL during the mission. The saved
map is re-anchored by `fix_map_origin` so that *the map frame coincides with the arena frame*
(origin at the arena centre, +x towards the targets), so the mission uses the official
coordinates without any conversion.

#figure(placement: auto, image("figures/tf.svg", width: 100%), caption: [TF tree of the robot during the mission.]) <fig:tf>

== Launch structure
The system is started by four launch files (@tab:launch). Short timer delays make sure each
node starts only after the nodes it depends on are up.

#figure(caption: [Launch files and start-up sequence.],
  table(columns: (auto, 1fr), align: left,
    table.header([Launch file], [Starts]),
    [`sim.launch.py`], [Gazebo with `arena.sdf`, robot spawn at (−2.4, −1.4, 0), `ros_gz_bridge`, `robot_state_publisher`, optional RViz],
    [`mapping.launch.py`], [sim + `slam_toolbox` (t = 5 s) + lifecycle manager for SLAM (t = 7 s) + optional `map_explorer` (t = 12 s)],
    [`navigation.launch.py`], [sim + `map_server`, `amcl` + Nav2 servers + lifecycle manager + `color_detector`],
    [`mission.launch.py`], [`mission` (waits for `navigate_to_pose`, then starts the timer) + `delivery_judge`],
  )) <tab:launch>

// ================================================================== 3
= Gazebo World and Robot

== Arena
The world `worlds/arena.sdf` reproduces the official layout exactly (@tab:arena, @fig:gzstart).

#figure(caption: [Arena geometry (arena frame, metres).],
  table(columns: (auto, 1fr), align: left,
    table.header([Element], [Specification]),
    [Outer walls], [6.0 × 4.0 m interior, 0.10 m thick, 0.50 m high],
    [Inner wall A], [x = −0.35; segments y ∈ [−2.0, −0.55] and [0.55, 2.0] (1.1 m gap in the middle)],
    [Inner wall B], [x = 0.90; segments y ∈ [−2.0, −1.0] and [0.2, 2.0] (gap y ∈ [−1.0, 0.2])],
    [Cubes], [0.18 m, 0.25 kg, μ = 0.5; red (−1.6, 1.2), green (−1.6, 0), blue (−1.6, −1.2)],
    [Target zones], [0.6 × 0.6 m, visual only; red (2.35, 1.2), green (2.35, 0), blue (2.35, −1.2)],
    [Start pose], [(−2.4, −1.4), yaw 0],
  )) <tab:arena>

#figure(placement: auto, image("figures/fig_gazebo_start.png", width: 78%), caption: [Gazebo Harmonic world at the start of mapping: cubes at their official start positions, pastel target zones on the right, robot leaving the start corner.]) <fig:gzstart>

== Robot model
The robot (`urdf/robot.urdf.xacro`, @fig:robot) is parameterised with Xacro properties, so every
dimension in @tab:robot is defined in one place and reused by the visual, collision and inertial
elements. `base_footprint` lies on the ground below the wheel axle centre.

#figure(placement: auto, image("figures/fig_robot_top.png", width: 92%), caption: [Top view of the robot with dimensions, sensors and the Nav2 footprint polygon.]) <fig:robot>

#figure(caption: [Robot parameters.],
  table(columns: (auto, 1fr), align: left,
    table.header([Part], [Value]),
    [Chassis], [0.40 × 0.30 × 0.20 m box, 4.0 kg, 0.04 m ground clearance, centre of mass 0.06 m behind the axle],
    [Drive wheels], [Ø 0.10 m, width 0.04 m, track 0.30 m, 0.3 kg each, μ = 1.2, sphere collision],
    [Caster], [Ø 0.05 m sphere at x = −0.15 m, frictionless],
    [Pusher], [plate 0.30 × 0.03 × 0.08 m at x = 0.23 m; two 0.14 m lips at ±17°, μ = 0.3],
    [Drive limits], [0.8 m/s, 1.5 rad/s; accelerations 1.5 m/s², 4.0 rad/s²],
  )) <tab:robot>

== Drive and physics model
The gz-sim *DiffDrive* system integrates the wheel speeds $omega_L, omega_R$ into the body twist
$ v = r (omega_R + omega_L) / 2, quad omega = r (omega_R - omega_L) / b, $ <eq:dd>
with wheel radius $r = 0.05$ m and track $b = 0.30$ m, and publishes the odometry and the
`odom → base_footprint` transform at 30 Hz. Gazebo uses the DART physics engine with a 2 ms step (500 Hz).
Two physical details turned out to matter (§7.4, issues 2 and 3): the centre of mass must lie
behind the axle, and the wheels must touch the floor in the wheel mid-plane. With cylinder
collisions, the contact moved to the inner wheel edge, which reduced the effective track
$b_"eff"$ to ≈ 0.263 m. By @eq:dd the robot then turned $b / b_"eff" approx 1.14$ times faster than
its odometry assumed. Sphere wheel collisions fix the contact point.

== Sensors
@tab:sensors summarises the three simulated sensors.

#figure(caption: [Simulated sensors.],
  table(columns: (auto, 1fr, auto), align: left,
    table.header([Sensor], [Configuration], [Frame]),
    [2D LiDAR], [gpu_lidar, 360° / 360 samples, 0.30–8.0 m, 10 Hz, mounted 0.25 m above the floor], [`lidar_link`],
    [RGB camera], [640 × 480, 80° horizontal FOV, 15 Hz, x = 0.20 m, z = 0.20 m, pitched 0.5 rad down], [`camera_optical_link`],
    [Odometry], [DiffDrive wheel odometry, 30 Hz], [`odom → base_footprint`],
  )) <tab:sensors>

The scan plane at 0.25 m is above the 0.18 m cubes. The map therefore contains only walls,
which is desirable because the cubes move. The cubes are handled by the camera and by the
keepout mask (§5.2).

== Fixed pusher
A flat plate pushes a cube unstably: any lateral offset makes the cube rotate and slide off.
Two lips angled 17° outward form a funnel, so a cube that touches the pusher off-centre is guided
back to the middle. The pusher is fused to the chassis (fixed joint), which satisfies the
no-manipulator rule. The funnel is part of the Nav2 footprint (@fig:robot), so the costmaps
account for it in collision checks.

// ================================================================== 4
= SLAM Toolbox Mapping

== Procedure
`ros2 launch cube_pusher mapping.launch.py explore:=true` runs the mapping pipeline:
+ Gazebo, the bridge and `robot_state_publisher` start.
+ `async_slam_toolbox_node` starts at t = 5 s. In ROS 2 Jazzy it is a *lifecycle* node: it
  publishes no `/map` until it is configured and activated. A `nav2_lifecycle_manager`
  (`autostart: true`) performs both transitions at t = 7 s.
+ `map_explorer` drives a fixed 19-waypoint route through every room. Each waypoint keeps ≥ 0.5 m
  from the walls, because the pusher lips sweep a 0.42 m radius during in-place turns.
+ `map_saver_cli` saves `arena.pgm`/`arena.yaml`. `fix_map_origin` shifts the map origin by the
  start pose, so the map frame becomes the arena frame.

Teleoperation with `teleop_twist_keyboard` is supported as an alternative to the scripted route.

== LiDAR–odometry–TF set-up
SLAM Toolbox reads `/scan` (frame `lidar_link`), uses `odom → base_footprint` as the motion
prior, and publishes `map → odom` every 20 ms. All nodes run on simulation time
(`use_sim_time: true`), so TF look-ups are consistent with the sensor timestamps.

== Key parameters
@tab:slam lists the SLAM Toolbox parameters that differ from the defaults or matter most,
with the reason for each value.

#figure(caption: [Main SLAM Toolbox parameters (`config/slam_toolbox.yaml`).],
  table(columns: (auto, auto, 1fr), align: (left, center, left),
    table.header([Parameter], [Value], [Rationale]),
    [`mode`], [mapping], [online asynchronous mapping],
    [`resolution`], [0.05 m], [enough for 0.10 m walls and 0.55 m+ gaps; small map],
    [`max_laser_range` / `min_laser_range`], [8.0 / 0.3 m], [matches the sensor; 8 m covers the arena diagonal (7.2 m)],
    [`minimum_travel_distance` / `_heading`], [0.15 m / 0.15 rad], [dense scan insertion in a small arena],
    [`do_loop_closing`], [true], [route revisits the start area],
    [`map_update_interval`], [2.0 s], [map refresh rate],
    [`solver_plugin`], [Ceres, `SPARSE_NORMAL_CHOLESKY`], [standard pose-graph back end],
  )) <tab:slam>

== Resulting map
@fig:growth shows how the map grows along the scripted route.

#figure(placement: auto, image("data/fig_map_growth.png", width: 100%), caption: [Map built by SLAM Toolbox at four moments of the mapping run; the 19-waypoint route ends after about 160 s, so the last panel is the final map (robot path in orange, current pose as a dot).]) <fig:growth>

The saved map (@fig:map) has #M.map.cells.at(0) × #M.map.cells.at(1) cells at #M.map.resolution m/cell. We compared every occupied cell with the
true wall geometry from the SDF file (@fig:mapacc):
- mean distance to the true wall surface: #cm(M.map.occ_dist_mean_m) cm, about a third of a cell;
- 95th percentile: #cm(M.map.occ_dist_p95_m) cm;
- #fmt(M.map.occ_within_5cm * 100) % of the occupied cells lie within one cell (5 cm) of a wall;
- #fmt(M.map.wall_face_coverage_7_5cm * 100, d: 0) % of the wall faces visible from inside the arena are covered by an occupied cell within 7.5 cm.

#grid(columns: (1fr, 1fr), gutter: 10pt,
  [#figure(image("figures/fig_map.png", width: 100%), caption: [Saved occupancy grid `arena.pgm` (white free, black occupied).]) <fig:map>],
  [#figure(image("data/fig_map_accuracy.png", width: 100%), caption: [Occupied cells coloured by distance to the true walls (dashed).]) <fig:mapacc>],
)

// ================================================================== 5
= Nav2 Navigation

== Localisation with AMCL
`map_server` loads `arena.yaml`. AMCL uses the differential motion model and the likelihood-field
laser model, and starts at the official start pose (`set_initial_pose: true`), so no manual
"2D Pose Estimate" is needed. @tab:amcl lists the main parameters.

#figure(caption: [Main AMCL parameters.],
  table(columns: (auto, auto, 1fr), align: (left, center, left),
    table.header([Parameter], [Value], [Rationale]),
    [`robot_model_type`], [DifferentialMotionModel], [matches the drive],
    [`alpha1…alpha5`], [0.1], [low odometry noise in simulation],
    [`laser_model_type`], [likelihood_field], [smooth, robust measurement model],
    [`max_beams`], [90], [one beam every 4°],
    [`min/max_particles`], [500 / 2000], [enough for a 6 × 4 m map],
    [`update_min_d` / `update_min_a`], [0.05 m / 0.1 rad], [frequent filter updates],
    [`initial_pose`], [(−2.4, −1.4, 0)], [official start pose],
  )) <tab:amcl>

== Costmaps, footprint and the cube keepout mask
Both costmaps use the true robot outline *including the funnel* (8 vertices, @fig:robot), padded
by 1 cm. The global costmap stacks a static, an obstacle and an inflation layer; the local costmap
is a 3 × 3 m rolling window with obstacle and inflation layers. Inflation radius is 0.40 m with
cost scaling 5.0.

The cubes are below the scan plane and are therefore invisible to the obstacle layers. The
mission node publishes its current cube estimates as an `OccupancyGrid` mask, which
`nav2_costmap_2d::KeepoutFilter` applies to both costmaps:
- each cube that must *not* be disturbed is a lethal square of side 0.22 m, with a soft halo
  out to 0.50 m, so the planner routes around it;
- the *cube being pushed* is written as value 99 instead of 100. It maps to cost 251: above
  every inflation cost, so the planner still avoids it, but below the inscribed and lethal
  levels (253, 254). This lets the controller finish the approach to a pose 10–25 cm behind
  the cube without its collision check aborting the goal (issue 4 in §7.4).

The mask is republished whenever an estimate changes, so the costmaps follow the cubes as they
move.

== Planner, controller and behaviours
@tab:ctrl lists the planner, controller and goal-checker settings.

#figure(caption: [Planner, controller and goal-checker parameters.],
  table(columns: (auto, auto, 1fr), align: (left, center, left),
    table.header([Parameter], [Value], [Rationale]),
    [Planner], [NavFn (Dijkstra), tolerance 0.2 m], [optimal grid paths; tiny map],
    [Controller], [Regulated Pure Pursuit], [smooth tracking; native collision checking],
    [`desired_linear_vel`], [0.45 m/s], [fast but well below the 0.8 m/s limit],
    [`lookahead_dist` (min/max)], [0.45 (0.25 / 0.8) m], [stable through 1.1 m gaps],
    [`use_rotate_to_heading`], [true, min angle 0.6 rad], [turn in place before driving],
    [`use_collision_detection`], [true, 1.0 s horizon], [uses the full footprint],
    [`allow_reversing`], [false], [the pusher must face forward],
    [Goal checker], [0.08 m, 0.10 rad], [pre-push pose accuracy],
  )) <tab:ctrl>

`behavior_server` provides spin, back-up, drive-on-heading and wait recoveries, triggered by the
default navigate-to-pose behaviour tree. On top of that, the mission retries a failed goal up to
three times after backing up 0.15 m.

== Localisation accuracy
We compared AMCL's estimate (`map → base_footprint`, 5 Hz) with the Gazebo ground truth over all
recorded missions (@fig:locerr):
- position error: RMSE between #cm(calc.min(..R.map(r => r.loc_rmse_m))) and #cm(calc.max(..R.map(r => r.loc_rmse_m))) cm, maximum #cm(calc.max(..R.map(r => r.loc_max_m))) cm;
- heading error: RMSE ≤ #fmt(calc.max(..R.map(r => r.yaw_rmse_deg))) °, maximum #fmt(calc.max(..R.map(r => r.yaw_max_deg))) °.

The error depends on where the robot is rather than on how long it has been driving (@tab:locarea).
In the left and middle rooms it averages 2–3 cm. In the right-hand room (x > 0.9 m) it averages
about 5 cm, almost entirely a consistent bias of −5 cm in x that is the same in all three runs.
The map is accurate there: the mapped east wall and wall B lie within 2.5 cm of their true
positions. The bias is therefore a property of AMCL's fit in that room, not of the map. It stays
below 10 cm and never diverges, which is within the tolerances of the mission. The camera
re-measures every cube in the map frame before each push, so the robot and the cube estimate
share the same offset, and the push geometry is unaffected.

#figure(caption: [Mean AMCL position error by arena region (all three runs).],
  table(columns: (auto, auto, auto, auto), align: (left, right, right, right),
    table.header([Region], [Mean error], [Mean $Delta x$], [Mean $Delta y$]),
    [left room (x < −0.35 m)], [2.0–2.5 cm], [+1.2…+1.9 cm], [−0.3…+0.1 cm],
    [middle room], [2.1–2.7 cm], [−2.0…−1.6 cm], [+0.4…+1.1 cm],
    [right room (x > 0.9 m)], [5.1–5.5 cm], [−5.2…−4.9 cm], [+0.9…+1.6 cm],
  )) <tab:locarea>

#figure(placement: auto, image("data/fig_localisation_error.png", width: 96%), caption: [AMCL position and heading error against Gazebo ground truth for every recorded run.]) <fig:locerr>

// ================================================================== 6
= Perception and Mission Logic

== Colour and position detection
`color_detector` processes every camera frame in four steps.

*1. Segmentation.* The image is converted to HSV. Each colour has a hue band (red 0–8 and
172–180, green 45–80, blue 105–130), and saturation must be ≥ 150 and value ≥ 60. The
saturation threshold rejects the pastel target zones. A 3×3 morphological opening removes
noise, and the largest connected component of each colour is kept if its area is ≥ 60 px.

*2. Ground-plane projection.* Let $(u, v)$ be the bottom-centre pixel of the blob, $K$ the
camera intrinsics and $(R, t)$ the pose of `camera_optical_link` in `map` from TF. The viewing
ray is intersected with the floor $z = 0$:
$ bold(d) = R K^(-1) vec(u, v, 1), quad s = - t_z / d_z, quad bold(p) = t + s bold(d). $ <eq:ray>
The bottom-centre pixel is the cube's near bottom edge, so the cube centre (@eq:centre) is half a cube
($a = 0.18$ m) further along the horizontal ray direction:
$ bold(c) = bold(p)_(x y) + a / 2 dot bold(d)_(x y) / norm(bold(d)_(x y)). $ <eq:centre>

*3. Consistency checks.* A detection is rejected when
- the cube is farther than 4.5 m;
- the blob touches the image border;
- another cube's colour fills more than 20 % of the 4-pixel band directly below the blob, so
  its bottom edge is hidden (occlusion check); or
- the blob is wider than the cube can appear at the estimated distance $rho$. The cube's widest
  projection is its diagonal $a sqrt(2)$, so we require
  $ w <= k dot f_x dot (a sqrt(2)) / rho, quad k = 1.25. $ <eq:size>

Both of the last two checks target the same failure: if the bottom edge of a cube is hidden,
@eq:ray lands the point too far away (§6.2). The occlusion check catches the case directly
when the occluder is another cube. The size check catches a large error from any occluder, because the blob
then looks too wide for the estimated distance.

*4. Fusion in the mission.* @fig:cam shows the detector output in RViz. The mission takes the *median* of the fresh detections within a
1.2 s window, gated to ±0.45 m around the expected cube position.

#figure(grid(columns: 2, gutter: 8pt, image("figures/fig_camera_red.png"), image("figures/fig_camera_blue.png")),
  caption: [Detector output in RViz: red cube during the approach (left) and blue cube in the funnel during a push (right).]) <fig:cam>

== Detection accuracy
#let dets(c) = R.map(r => r.det.at(c))
#let dmean(c) = { let v = dets(c).filter(d => d.n > 0); v.map(d => d.mean_m * d.n).sum() / v.map(d => d.n).sum() }
#let dn(c) = dets(c).map(d => d.n).sum()
#let dp95(c) = calc.max(..dets(c).filter(d => d.n > 0).map(d => d.p95_m))
Every published detection was compared with the ground-truth cube centre at the same instant.
Only instants when the cube was at rest were used, so pushes do not blur the comparison. Results
are in @tab:det and @fig:deterr. The error grows with distance, because one pixel covers more
floor farther away. At the pre-push pose (0.4–0.7 m) it is a few centimetres, well inside the
0.10 m re-navigation threshold.

#figure(caption: [Detection error against ground truth (all recorded runs).],
  table(columns: (auto, auto, auto, auto), align: (left, right, right, right),
    table.header([Cube], [Detections], [Mean error], [95th percentile]),
    ..("red", "green", "blue").map(c => ([#c], [#dn(c)], [#cm(dmean(c)) cm], [#cm(dp95(c)) cm])).flatten(),
  )) <tab:det>

#figure(placement: auto, image("data/fig_detection_error.png", width: 96%), caption: [Detection error as a function of the camera-to-cube distance.]) <fig:deterr>

The first evaluation run, before the size check existed, showed green-cube outliers of up to 2.9 m
(mean #cm(M.at("pre_fix_green_mean", default: 0.337)) cm). At that time the green cube was
already in its zone, and the cube being pushed hid its bottom edge. The mission's gating had
already rejected these outliers, so delivery was unaffected. The occlusion and size checks
(§6.1) now remove them at the source.

== Push planning
Each cube travels along straight segments between cube-centre waypoints (`config/mission.yaml`,
@tab:plan). Cubes are pushed in the order green, red, blue: green's straight path through both
gaps never passes near the other cubes, and the red and blue paths each pass far from the
cubes already delivered.

#figure(caption: [Push plan (cube-centre waypoints, arena frame).],
  table(columns: (auto, 1fr, auto), align: left,
    table.header([Cube], [Waypoints], [Pre-push gaps]),
    [green], [(−1.6, 0) → (2.35, −0.10)], [0.25 m],
    [red], [(−1.6, 1.2) → (−0.75, 0.20) → (1.60, −0.25) → (2.35, 1.15)], [0.10 / 0.25 / 0.15 m],
    [blue], [(−1.6, −1.2) → (−0.75, −0.20) → (1.60, −0.50) → (2.35, −1.15)], [0.10 / 0.25 / 0.15 m],
  )) <tab:plan>

For a cube at $bold(C)$ and the next waypoint $bold(T)$, with unit direction
$hat(bold(d)) = (bold(T) - bold(C)) / norm(bold(T) - bold(C))$, the pre-push pose is
$ bold(S) = bold(C) - hat(bold(d)) (h + g), quad psi_S = "atan2"(hat(d)_y, hat(d)_x), $ <eq:staging>
where $h = 0.335$ m is the distance from `base_footprint` to the centre of a cube held in the
funnel, and $g$ is the pre-push gap. For every segment, $g$ is the largest value ≤ 0.25 m for
which a full in-place rotation at $bold(S)$ keeps ≥ 3 cm between the footprint and every wall.
This was checked offline against the wall geometry.

== Mission state machine
@fig:fsm shows the state machine executed for every segment.

#figure(placement: auto, image("figures/fsm.svg", width: 58%), caption: [Mission state machine for one push segment.]) <fig:fsm>

+ *NAVIGATE* — send a `navigate_to_pose` goal to $bold(S)$. On failure, back up 0.15 m and retry
  (≤ 3 attempts).
+ *PERCEIVE* — re-measure the cube with the camera and recompute @eq:staging. If the robot is
  more than 0.10 m off the new push line, navigate again.
+ *APPROACH + PUSH* — closed-loop pushing along the line (§6.5).
+ *BACK OFF + VERIFY* — reverse 0.30 m, so the whole cube is visible, and re-detect it. If the
  cube is farther than the tolerance (0.12 m at an intermediate waypoint, 0.10 m at the last
  one) from the waypoint, push again from its measured position.
+ *ZONE CHECK* — after the last segment, check whether the cube is *fully* inside the zone. If
  not, and more than 30 s remain, push it towards the zone centre.

== Controlled pushing
During a push the robot base follows the line $bold(B)(s) = bold(C) + hat(bold(d)) (s - h)$
with a pure-pursuit law. Here $s$ is the progress along the line and $e_perp$ the signed lateral
error. The look-ahead point lies 0.30 m ahead on the line, and $e_theta$ is the heading error
towards it. The commands (@eq:push) are
$ omega = "clip"(2.5 e_theta, plus.minus 0.6 "rad/s"), quad v = v_"phase" dot max(0.3, cos e_theta), $ <eq:push>
with three speed phases:
- $v_"phase"$ = 0.12 m/s until contact;
- 0.20 m/s while pushing;
- 0.08 m/s in the last 0.15 m.

The push is aborted if $|e_perp|$ exceeds 0.20 m. Because the camera re-measures the cube after
every segment, errors do not accumulate across segments.

== Delivery criterion
#block(breakable: false)[A cube of side $a = 0.18$ m is *fully* inside a zone of side $z = 0.6$ m centred at
$(x_z, y_z)$ if
$ |x_c - x_z| <= (z - a) / 2 = 0.21 "m" quad and quad |y_c - y_z| <= 0.21 "m". $ <eq:deliv>]
The mission applies @eq:deliv with an extra 1 cm margin to its own estimate. The independent
referee `delivery_judge` applies it to the Gazebo ground truth, read directly with `gz topic`,
and times each delivery from the `MISSION START` message.

// ================================================================== 7
= Simulation Results

== Test set-up
All tests ran in a UTM virtual machine on an Apple-silicon Mac: arm64 Ubuntu 24.04.5 with
software rendering (llvmpipe). Gazebo ran at a real-time factor of ≈ 1.0; the measured sensor
rates were 9.8 Hz (LiDAR) and 12.8 Hz (camera). Each recorded run started from a fresh
simulation. Navigation was launched headless and the mission was started with no manual input.
An evaluation recorder, not part of the robot, logged:
- Gazebo ground truth at 4 Hz;
- the AMCL pose at 5 Hz;
- every detection;
- every status message.

== Mission results
#figure(caption: [Recorded autonomous runs with the final code. Delivery times are from the ground-truth referee.],
  table(columns: (auto, auto, auto, auto, auto, auto, auto), align: (left, right, right, right, center, right, right),
    table.header([Run], [Green], [Red], [Blue], [Delivered], [Mission end], [Path length]),
    ..R.enumerate().map(((i, r)) => (
      [#(i + 1)], [#fmt(r.judge.at("green", default: 0)) s], [#fmt(r.judge.at("red", default: 0)) s], [#fmt(r.judge.at("blue", default: 0)) s],
      [*#r.delivered/3*], [#fmt(r.mission_time) s], [#fmt(r.path_length_m) m])).flatten(),
    table.hline(stroke: 0.5pt),
    [mean ± sd], [#fmt(mean(R.map(r => r.judge.green))) ± #fmt(sd(R.map(r => r.judge.green)))], [#fmt(mean(R.map(r => r.judge.red))) ± #fmt(sd(R.map(r => r.judge.red)))], [#fmt(mean(R.map(r => r.judge.blue))) ± #fmt(sd(R.map(r => r.judge.blue)))], [#R.map(r => r.delivered).sum()/#(3 * R.len())], [#fmt(mean(R.map(r => r.mission_time))) ± #fmt(sd(R.map(r => r.mission_time)))], [#fmt(mean(R.map(r => r.path_length_m))) m],
  )) <tab:results>

All three cubes were delivered in every run (@tab:results, @fig:timeline, @fig:gz):
- the whole mission used #fmt(mean(R.map(r => r.mission_time)) / 4.8, d: 0) % of the time limit on average;
- the spread between runs is a few seconds;
- in total, #R.map(r => r.nav_goals - r.nav_failures).sum() of the #R.map(r => r.nav_goals).sum() Nav2 pre-push goals succeeded.

The robot base never came closer than #cm(calc.min(..R.map(r => r.min_base_to_wall_m)), d: 0) cm to a wall. Final cube offsets from the zone centres
are in @tab:final; all are well inside the ±21 cm limit of @eq:deliv.

#figure(placement: auto, image("figures/fig_gazebo_final.png", width: 72%), caption: [Gazebo at the end of a mission: all three cubes fully inside their target zones.]) <fig:gz>

#figure(placement: auto, image("data/fig_timeline.png", width: 100%), caption: [Delivery timeline of each recorded run (ground-truth referee).]) <fig:timeline>

#figure(caption: [Final cube offset from its zone centre (ground truth, $Delta x$, $Delta y$ in cm; limit ±21 cm).],
  table(columns: (auto, 1fr, 1fr, 1fr), align: (left, center, center, center),
    table.header([Run], [Red], [Green], [Blue]),
    ..R.enumerate().map(((i, r)) => ([#(i + 1)],
      ..("red", "green", "blue").map(c => { let o = r.final_offset.at(c); [(#cm(o.at(0), d: 0), #cm(o.at(1), d: 0))] }))).flatten(),
  )) <tab:final>

@fig:traj shows the ground-truth trajectories of the robot and the three cubes in the fastest
run. The red and blue cubes take three segments each; the robot repositions between segments.
@fig:rviz shows the same kind of run in RViz.

#figure(placement: auto, image("data/fig_trajectory.png", width: 92%), caption: [Ground-truth trajectories of the robot (coloured by time) and the cubes (open square: start, filled square: end) over the saved map, fastest run.]) <fig:traj>

#figure(placement: auto, image("figures/fig_rviz_mission.png", width: 82%), caption: [RViz during a mission: green and red delivered; NavFn's global plan (green line) leads to the blue cube; the keepout halos are visible around the cube estimates.]) <fig:rviz>

== Development history
Before the final configuration, the mission was tested on 24 November 2026 as each subsystem was
completed. The first full run delivered only the green cube (1/3). The red and blue approaches
were aborted 893 times by the controller's collision check. After the keepout fix (issue 4
below), every run delivered 3/3:
- two headless runs: 212.7 s and 208.4 s;
- one run with the Gazebo GUI and RViz open: 183.3 s.

Together with the recorded runs in @tab:results, the cube-pushing mission succeeded in every run
since that fix.

== Issues encountered and solutions
@tab:issues lists the problems found during integration, in the order they were found. Each row
gives the symptom, the root cause and the fix, together with the evidence that the fix worked.

#figure(caption: [Problems found during integration, their root causes and fixes.],
  table(columns: (auto, 1fr, 1.15fr, 1fr), align: left,
    table.header([\#], [Symptom], [Root cause], [Fix and evidence]),
    [1], [`map_saver` timed out; no `/map`], [In Jazzy `slam_toolbox` is a lifecycle node; it stayed *unconfigured*], [Lifecycle manager in `mapping.launch.py`; `/map` published, map saved],
    [2], [Odometry drifted from ground truth during in-place turns], [Cylinder wheel collisions touched the floor at their inner edge, so $b_"eff"$ ≈ 0.263 m and the robot turned 14 % more than odometry reported], [Sphere wheel collisions; odometry equals ground truth after full rotations and the 19-waypoint route],
    [3], [Robot tipped onto the pusher and dragged it], [Centre of mass ahead of the axle], [Centre of mass 6 cm behind the axle],
    [4], [Red and blue pre-push goals failed with "collision ahead" (893 warnings)], [The pushed cube was lethal in the keepout mask; RPP's collision check stopped the robot 10–25 cm short of it], [Active cube at cost 251, others lethal; 1/3 → 3/3],
    [5], [Referee never reported a delivery], [`ros_gz_bridge` drops model names when converting `Pose_V` to `TFMessage`], [Referee reads `/world/arena/pose/info` with `gz topic`; deliveries confirmed],
    [6], [Green-cube detection outliers up to 2.9 m], [Bottom edge hidden by the pushed cube, so the ground ray landed too far away], [Occlusion, size-consistency (@eq:size) and border checks],
  )) <tab:issues>

Two environment issues were also solved:
- After a kernel update the VM hung at boot with the OpenGL display device. Switching to
  `virtio-gpu-pci` (software rendering) fixed it.
- The release-upgrade prompt was disabled, because ROS 2 Jazzy requires Ubuntu 24.04.

// ================================================================== 8
= Reproduction Instructions

== Software versions
@tab:versions lists the versions of the course-announced stack used for all results in this report.

#figure(caption: [Software versions used (full list in `versions.txt`).],
  table(columns: (1fr, auto), align: (left, left),
    table.header([Component], [Version]),
    [Ubuntu (arm64, UTM VM)], [24.04.5 LTS (Noble)],
    [ROS 2 Jazzy desktop (`ros-jazzy-desktop`)], [0.11.0],
    [Gazebo Sim (Harmonic)], [8.15.0],
    [`ros-jazzy-ros-gz-sim` / `ros-gz-bridge`], [1.0.25],
    [`ros-jazzy-slam-toolbox`], [2.8.5],
    [`ros-jazzy-navigation2` (incl. AMCL, RPP)], [1.3.14],
    [`ros-jazzy-cv-bridge` / `python3-opencv`], [4.1.0 / 4.6.0],
    [`ros-jazzy-xacro` / `robot-state-publisher`], [2.1.1 / 3.3.4],
  )) <tab:versions>

== Build and run
```bash
# dependencies (one-time)
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-slam-toolbox \
                 ros-jazzy-navigation2 ros-jazzy-cv-bridge python3-opencv
# build
source /opt/ros/jazzy/setup.bash
cd ~/cse412_ws && rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install && source install/setup.bash

# 1) mapping (optional: the saved map is included in the package)
ros2 launch cube_pusher mapping.launch.py explore:=true
ros2 run nav2_map_server map_saver_cli -f ~/cse412_ws/src/cube_pusher/maps/arena
ros2 run cube_pusher fix_map_origin ~/cse412_ws/src/cube_pusher/maps/arena.yaml

# 2) localisation + Nav2 (Gazebo GUI and RViz; gui:=false rviz:=false for headless)
ros2 launch cube_pusher navigation.launch.py

# 3) timed autonomous mission + referee (no input after this command)
ros2 launch cube_pusher mission.launch.py
```

== Package structure
```text
cube_pusher/
├── urdf/robot.urdf.xacro        robot model: chassis, wheels, pusher, sensors
├── worlds/arena.sdf             arena, inner walls, cubes, target zones
├── config/  bridge.yaml  slam_toolbox.yaml  nav2_params.yaml  mission.yaml
├── maps/arena.{yaml,pgm}        saved SLAM map (map frame = arena frame)
├── launch/  sim  mapping  navigation  mission  (.launch.py)
├── cube_pusher/
│   ├── color_detector.py        HSV segmentation, projection, checks
│   ├── mission.py               state machine, keepout mask, pushing
│   ├── map_explorer.py          scripted mapping route
│   ├── fix_map_origin.py        re-anchors the saved map to the arena frame
│   └── delivery_judge.py        ground-truth referee (evaluation only)
├── rviz/cube_pusher.rviz
└── README.md
```

// ================================================================== 9
= Conclusion and Limitations

== Conclusion
The system meets every requirement of the brief:
- SLAM Toolbox builds an accurate map (mean wall error #cm(M.map.occ_dist_mean_m) cm).
- AMCL localises to within a few centimetres.
- Nav2 brings the robot to precise pre-push poses.
- The camera pipeline and the closed-loop push controller deliver all three cubes.

In #R.len() recorded runs the robot delivered #R.map(r => r.delivered).sum()/#(3 * R.len()) cubes, using
#fmt(mean(R.map(r => r.mission_time))) s of the 480 s on average. Three lessons generalise beyond this project:
+ Validate simulated physics against ground truth *before* tuning navigation. A wrong wheel
  contact model looked like a localisation problem.
+ Model the real footprint, including the pusher, and treat the object being manipulated
  differently from obstacles in the costmap.
+ Make perception self-checking with known object geometry, rather than relying only on
  downstream filtering.

== Limitations and future work
- The push plan is fixed for the official layout. The cube positions are always re-measured by
  the camera, but a different layout needs new waypoints. A planner that searches over push
  segments, for example on a graph of collision-free pre-push poses, would remove this.
- Pushing does not control the cube's orientation; the funnel only centres the cube. This is
  sufficient because the zones are 0.42 m larger than the cube.
- Cubes are invisible to the LiDAR. Collision avoidance with cubes therefore depends on the
  camera-based keepout mask; a cube that has never been seen is not protected.
- The robot was tested only in simulation, with software rendering.

// ================================================================== refs
#heading(numbering: none)[References]
#set enum(numbering: "[1]", spacing: 0.5em)
#set par(leading: 0.5em)
#set text(size: 9pt)
+ Open Robotics, _ROS 2 Jazzy Jalisco Documentation_, 2024. https://docs.ros.org/en/jazzy/
+ Open Robotics, _Gazebo Harmonic Documentation_. https://gazebosim.org/docs/harmonic/
+ S. Macenski and I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world," _Journal of Open Source Software_, vol. 6, no. 61, p. 2783, 2021.
+ S. Macenski, F. Martín, R. White and J. Ginés Clavero, "The Marathon 2: A Navigation System," in _Proc. IEEE/RSJ IROS_, 2020, pp. 2718–2725.
+ S. Macenski, S. Singh, F. Martín and J. Ginés, "Regulated Pure Pursuit for Robot Path Tracking," _Autonomous Robots_, vol. 47, pp. 685–694, 2023.
+ Nav2 project, _Navigating with Keepout Zones_ (Keepout Filter tutorial). https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html
+ D. Fox, W. Burgard, F. Dellaert and S. Thrun, "Monte Carlo Localization: Efficient Position Estimation for Mobile Robots," in _Proc. AAAI_, 1999, pp. 343–349.
+ R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," Carnegie Mellon University, Tech. Rep. CMU-RI-TR-92-01, 1992.
+ Open Robotics, _ros_gz: ROS 2 ↔ Gazebo integration_. https://github.com/gazebosim/ros_gz
+ G. Bradski, "The OpenCV Library," _Dr. Dobb's Journal of Software Tools_, 2000. https://docs.opencv.org/
+ A. Bayrak, _CSE412 Robotics lecture notes and project brief "Autonomous Object-Pushing Challenge"_, Istanbul Health and Technology University, 2026.

// ================================================================== appendix
#pagebreak()
#set text(size: 10.5pt)
#set heading(numbering: "A.1")
#counter(heading).update(0)
= Appendix: Key Code Excerpts

== Keepout mask with a soft cost for the active cube (`mission.py`)
```python
for c in COLOURS:
    cx, cy = self.cubes[c]
    dist = np.hypot(gx - cx, gy - cy)
    box = (np.abs(gx - cx) <= self.cube_half + 0.02) & (np.abs(gy - cy) <= self.cube_half + 0.02)
    grid = np.maximum(grid, np.where(dist < 0.50, 20, 0).astype(np.int8))   # soft halo
    grid = np.maximum(grid, np.where(dist < 0.40, 50, 0).astype(np.int8))
    grid[box] = 99 if c == self.active else 100      # 99 -> cost 251 (not lethal)
```

== Occlusion and size-consistency checks (`color_detector.py`)
```python
band = others[y + h:y + h + 4, x:x + w]            # 4 rows below the blob
occluded = band.size > 0 and float(band.mean()) / 255.0 > 0.2   # another cube below
dist3d = math.sqrt(rng ** 2 + (self.half - t[2]) ** 2)
w_max = fx * (2.0 * self.half * math.sqrt(2.0)) / max(dist3d, 1e-3)   # widest view: diagonal
too_wide = w > self.size_margin * w_max            # bottom edge hidden -> position wrong
cut = x <= 1 or (x + w) >= img.shape[1] - 2       # blob cut by the image border
if rng > self.max_range or touches_bottom or too_wide or cut or occluded:
    continue                                       # reject the detection
```

== Closed-loop push law (`mission.py`)
```python
rel = p - line_origin
s = float(rel @ d)                                   # progress along the push line
e = float(d[0] * rel[1] - d[1] * rel[0])             # signed lateral error
target = line_origin + d * (s + lookahead)
err = wrap(math.atan2(target[1] - p[1], target[0] - p[0]) - th)
v = self.v_approach if s < -0.03 else (self.v_slow if L - s < self.slow_zone else self.v_push)
if abs(e) > self.lateral_abort and s > 0.0:
    return False                                     # cube lost, retry from new estimate
self.cmd(v * max(0.3, math.cos(err)), max(-self.max_w, min(self.max_w, 2.5 * err)))
```
