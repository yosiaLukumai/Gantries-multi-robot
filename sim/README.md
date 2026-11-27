# Gantry simulation (Gazebo Harmonic)

Independent robots (A, B, C, ...) on a circular rail, watched from above by one
elevated camera at the ring centre — see the concept in [../README.md](../README.md).

## Configure → run
All settings are in **`sim/config.yaml`**:

| Setting | Meaning |
|---|---|
| `robots.count` | number of robots, spaced evenly (2 → 180°, 3 → 120°, 4 → 90°) |
| `robots.first_angle_deg` | where robot A starts (0 = right, 90 = top, 180 = left) |
| `robots.speeds` | default speed per robot for `drive.py` (rad/s) |
| `robots.colours` | colour of A, B, C, ... (name or `[r, g, b]` 0–1). Robots past the list get an auto-picked distinct hue; launcher warns if two are too similar |
| `gantry.orientation` | `up` = robots on top of the rail, box opening facing up; `down` = hanging (CAD orientation) |
| `gantry.rail_height` | rail height above the floor (m) |
| `gantry.ring_radius` | radius the robot centres travel on (m, CAD = 0.425). The CAD rail is moved in/out, profile unchanged |
| `camera.*` | overhead camera height above the rail, resolution, fps, field of view |

    ./sim/run_sim.sh                        # regenerates the model from config.yaml, then opens Gazebo
    python sim/tools/drive.py               # speeds from config.yaml
    python sim/tools/drive.py 0.5 0 -0.3    # A, B, C speeds in rad/s (+ = counter-clockwise from above)

Each launch also writes `models/gantry/robots.json` (label, link, topic, start angle, colour per robot) for the vision/controller nodes to read.

Change `config.yaml`, close Gazebo and run `run_sim.sh` again — that's all.
The launcher prints a WARNING if robots would overlap or leave the overhead camera's view, with the value to fix it.
`drive.py` works with any `python`: it restarts itself under `/usr/bin/python3`, where Gazebo's bindings live.

## Moving the view in Gazebo
Left-drag = pan, middle-drag or Shift + left-drag = orbit/rotate, scroll or right-drag = zoom.
Right-click a robot → *Move to* to centre on it. The overhead camera's own image is in the right panel.

## Topics (pure gz, no ROS bridge yet)
| What | Topic | Type |
|---|---|---|
| Robot speed (rad/s around ring) | `/gantry/carriage_<i>/cmd_vel` (1=A, 2=B, ...) | `gz.msgs.Double` |
| Overhead camera (image top = +Y) | `/overhead/camera` | `gz.msgs.Image` |
| Joint angles / speeds | `/world/gantry_ring/model/gantry/joint_state` | `gz.msgs.Model` |

    gz topic -t /gantry/carriage_2/cmd_vel -m gz.msgs.Double -p "data: 0.5"

Robots do not collide with each other yet (they pass through).

## Regenerating meshes from CAD
Needs `pip install cadquery-ocp` (use a venv).

    python sim/tools/export_parts.py "3D Modelling /ROLLER--ASSEMBLY--ROBOT-1.STEP" sim/models/gantry/meshes

`models/gantry/model.sdf` is generated — edit `config.yaml` or `tools/make_model.py`, not the SDF.
`_archive/` holds the old factory/basic worlds, the workcell table and the synchronous orbit demo.
