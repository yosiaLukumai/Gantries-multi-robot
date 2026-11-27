# ROS 2 workspace — `gantry_nodes`

ROS 2 (Jazzy) side of the gantry simulation: bridges Gazebo to ROS 2 and runs the
nodes that read the robots' joint angles and track the robots in the overhead camera.

## Build

```bash
cd ros_ws
colcon build
source install/setup.bash
```

## Run

Start Gazebo first (from the project root), then the ROS side:

```bash
./sim/run_sim.sh                                     # terminal 1: Gazebo
ros2 launch gantry_nodes ros.launch.py tracker:=true # terminal 2: bridges + nodes
```

| Launch option | Default | What it adds |
|---|---|---|
| `printer` | `true` | `angle_printer` |
| `viewer` | `false` | window showing `/overhead/camera` |
| `tracker` | `false` | `robot_tracker` + window showing `/vision/debug` |
| `robots_file` | auto | path to `sim/models/gantry/robots.json` |

Move a robot:

```bash
ros2 topic pub --once /gantry/carriage_1/cmd_vel std_msgs/msg/Float64 "{data: 0.5}"
```

## Nodes

| Node | Subscribes | Publishes | Does |
|---|---|---|---|
| `angle_printer` | joint states | — | prints each robot's angle θ and x, y on the ring (ground truth) |
| `frame_saver` | `/overhead/camera` | — | saves one camera frame as a PNG |
| `color_mask` | `/overhead/camera` | `/vision/mask` | black/white mask of one robot's colour (`-p robot:=A`) |
| `robot_tracker` | `/overhead/camera` | `/vision/debug`, `/vision/mask` | finds every robot by colour: outline, centre, trail |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/gantry/carriage_<i>/cmd_vel` | `std_msgs/Float64` (rad/s) | ROS 2 → Gazebo |
| `/world/gantry_ring/model/gantry/joint_state` | `sensor_msgs/JointState` | Gazebo → ROS 2 |
| `/overhead/camera` | `sensor_msgs/Image` (800×800 rgb8, 30 Hz) | Gazebo → ROS 2 |
| `/vision/debug`, `/vision/mask` | `sensor_msgs/Image` (bgr8) | from `robot_tracker` |

Robot names, colours, start angles and ring radius are read from
`sim/models/gantry/robots.json`, which `run_sim.sh` regenerates from `sim/config.yaml`.
Run nodes from the project root or `ros_ws/` so they find it.
