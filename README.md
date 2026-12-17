# bay_bot – PDE4430 Loading-Bay Robot (ROS 2 Jazzy + Gazebo Harmonic)

A differential-drive robot with a tall **funnel/cradle gripper** that pushes or carries a large
sphere, a small sphere and an upright cylinder through the opening of the loading bay, using
**physical contact only**.

---

## 1. Approach and design rationale

**Task:** deliver three objects of different shape/size into a three-walled bay whose opening is
marked by a coloured floor strip. Objects must be moved by contact; no teleport/attach plugins and
no Gazebo model-state topics are used.

**Robot design (see `urdf/bay_bot.urdf.xacro`)**

| Part | Design choice | Why |
|---|---|---|
| Drive | 2 powered wheels + 2 frictionless casters, wheel separation 0.29 m | Zero-radius turns for precise alignment at the opening; simple odometry |
| Gripper bar | Fixed full-height bar across the front | Back-stop the object is cradled against |
| Gripper arms | Two hinged, 0.20 m tall, 0.20 m long arms (ground height 0.02–0.22 m) | Contact a ball at/above its equator so it cannot roll under or over; works for the cylinder too |
| Open arms | Flare to ≈63° | Wide funnel tolerates aiming error |
| Closed arms | Cradle the object against the bar | Carries/pushes it straight; same hardware for all three objects |
| Friction | μ = 1.0 on arms/bar/wheels, 0 on casters | Grip on the object, grip on the floor, free turning |
| Lidar | 360°, on a mast above arm height | Arms do not block the scan; detects bay walls |
| Camera | 640×480, FOV 1.4 rad, on a mast, tilted 0.5 rad down | Looks over the arms to see objects and the floor strip |
| Footprint at spawn | 0.48 m × 0.34 m | Inside the required 0.5 × 0.5 m |

**Tuning rule:** `arm_top_g` (ground height of the arm tops) must be ≥ the large sphere's radius.

## 2. Architecture

```
 Gazebo (assessment_bay world)
   ├─ gz_ros2_control plugin ── controller_manager
   │      ├─ joint_state_broadcaster ──► /joint_states
   │      ├─ diff_drive_controller   ◄── /cmd_vel      ──► /odom, TF odom→base_link
   │      └─ arm_controller          ◄── /arm_controller/commands
   ├─ gpu_lidar sensor  ─┐
   └─ camera sensor      ├─► ros_gz_bridge ─► /scan, /camera/image_raw, /camera/camera_info, /clock
                         ┘
 robot_state_publisher ◄── robot_description (from xacro) ──► /tf, /tf_static
```

| Node | Role |
|---|---|
| `robot_state_publisher` | Publishes the TF tree from the URDF and `/joint_states` |
| `controller_manager` (inside Gazebo) | Runs the controllers |
| `joint_state_broadcaster` | Publishes joint positions/velocities |
| `diff_drive_controller` | Converts velocity commands to wheel speeds, computes odometry |
| `arm_controller` (ForwardCommandController) | Sets left/right arm angles |
| `parameter_bridge` (ros_gz_bridge) | Bridges Gazebo sensor/clock topics to ROS |
| `teleop_twist_keyboard` | Manual driving |

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | teleop → diff_drive_controller |
| `/odom` | `nav_msgs/Odometry` | diff_drive_controller → |
| `/arm_controller/commands` | `std_msgs/Float64MultiArray` `[left, right]` | user → arm_controller |
| `/scan` | `sensor_msgs/LaserScan` | lidar → |
| `/camera/image_raw` | `sensor_msgs/Image` | camera → |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | camera → |
| `/joint_states`, `/tf`, `/tf_static`, `/clock` | standard | — |

Arm command convention: **open = `[1.0, -1.0]`**, **close = `[-0.6, 0.6]`** (left, right; mirror images).

> Add your RQT graph screenshot here: `ros2 run rqt_graph rqt_graph`.

## 3. Package layout

```
bay_bot/
├── urdf/bay_bot.urdf.xacro        # robot model, sensors, ros2_control, Gazebo plugin
├── config/controllers.yaml        # controller_manager + diff drive + arm controller
├── config/bridge.yaml             # ros_gz_bridge topic list
├── launch/spawn_robot.launch.py   # robot_state_publisher, spawn, bridge, controllers
├── package.xml / CMakeLists.txt
└── README.md
```

## 4. Install and build

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro
cd ~/ros2_ws/src
git clone https://github.com/sameerkishore/ros2_assessment_world.git
git clone <this repository>
cd ~/ros2_ws && rosdep install --from-paths src -yi
colcon build --symlink-install && source install/setup.bash
```

## 5. Run

Each command in its own terminal, with `source ~/ros2_ws/install/setup.bash`.

1. **World** – launch it with the command in the `ros2_assessment_world` README. Press Play if paused.
2. **Robot**
   ```bash
   ros2 launch bay_bot spawn_robot.launch.py x:=0.0 y:=0.0 yaw:=0.0
   ```
3. **Verify** – `ros2 control list_controllers` (three controllers `active`), `ros2 topic hz /scan`.
4. **Drive**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
   ```
5. **Gripper**
   ```bash
   ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, -1.0]}"   # open
   ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [-0.6, 0.6]}"   # close
   ```
6. **Visualise** (optional) – `rviz2 --ros-args -p use_sim_time:=true`, Fixed Frame `odom`; add RobotModel, TF, LaserScan `/scan`, Image `/camera/image_raw`.

**Delivery procedure:** open arms → drive square onto the object → (sphere) push straight through the
strip into the bay, or close arms to cradle and carry → drive through the opening → open arms and reverse out.

## 6. Troubleshooting

| Symptom | Fix |
|---|---|
| No `/scan` or `/camera/*` data | World must contain the `gz-sim-sensors-system` plugin (`ogre2`); check `gz topic -l` |
| Robot does not move | `ros2 topic info /cmd_vel` must be `TwistStamped`; check controllers are active |
| Object slips out of the gripper | Increase `arm_top_g` / lower `arm_bottom_g`, raise arm `effort` or close further |
| Robot spawns in a wall | Change `x:=` / `y:=` |

## 7. Compliance with the brief

* Spawn footprint 0.48 × 0.34 m (≤ 0.5 × 0.5 m).
* Objects are moved only by contact – no plugins/services/joints that teleport, set pose or attach.
* `/model_states` and other Gazebo pose topics are not used.
* Third-party nodes used and why: `robot_state_publisher` (TF), `ros2_control` controllers (standard
  diff-drive and joint control), `ros_gz_bridge` (sensor data into ROS), `teleop_twist_keyboard` (manual control).

## 8. Possible extensions (towards autonomous operation)

* HSV colour detection of the floor strip and objects from `/camera/image_raw`.
* Lidar wall detection of the bay to align perpendicular to the opening.
* A state machine: search → approach → capture → deliver → release → reverse.

## 9. Git workflow

Small, separate commits (model, controllers, launch, docs, each new feature on its own branch merged
into `main`).
# PDE4430-coursework
