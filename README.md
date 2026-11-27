# Gantry — vision-based control of multiple robots on a circular path

Several robots move independently around a circular rail while one overhead
camera watches them from above. The project explores using that camera as the
feedback for a central ROS 2 controller that keeps each robot on its path, keeps
the robots in sync with each other, and stops them from colliding.

> Work in progress.

## Research concept

Industrial systems often run several robots or carriages on a shared path. Each one
usually has its own motor controller, but nothing watches the group as a whole, so
small differences in load, friction or motor response let them drift out of step
and, in the worst case, collide.

This project asks: **can a single overhead camera act as the shared sensor that
coordinates all of them?**

```
        side view                               top view (what the camera sees)

           [ camera ]                                    B ●
               │  looks down                           ╱
               ▼                                ●─────○       ○ = ring centre
     ●───────────────────●   robots on rail     A      ╲      ● = robots A, B, C
   ══════════════════════    circular rail              C ●
       │      │      │
```

### What we're trying to achieve

1. **Tracking** — each robot follows its own reference motion around the circle.
2. **Synchronisation** — robots keep the right spacing between each other (e.g. 120° apart for three).
3. **Safety** — the system notices robots getting too close and slows or stops them before a collision.
4. **Robustness** — it keeps working with realistic problems: friction, different robots,
   camera noise and delays.

The camera-based controller is compared against the same controller using perfect
simulator positions, to measure exactly what vision feedback costs and what it adds.

## How it works

```mermaid
flowchart LR
    CAM["Overhead camera"] -->|images| VIS["Vision node<br/>finds each robot by colour<br/>→ angle on the ring"]
    VIS -->|robot angles| CTRL["Master controller<br/>tracking (PID) · sync · safety"]
    REF["Reference path"] --> CTRL
    CTRL -->|speed command| A["Robot A"]
    CTRL -->|speed command| B["Robot B"]
    CTRL -->|speed command| C["Robot C"]
    A & B & C -.->|move| CAM
```

Built in stages: CAD model → Gazebo simulation → ROS 2 nodes for vision and control →
realistic disturbances and experiments → real hardware.

## What's inside

- `3D Modelling /` — SolidWorks parts and assemblies
- `sim/` — Gazebo simulation (configurable number of robots, colours, ring size, overhead camera)
- `ros_ws/` — ROS 2 nodes: Gazebo bridges, joint-angle readout, colour-based robot tracking ([ros_ws/README.md](ros_ws/README.md))

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- ros_gz (ROS 2 ↔ Gazebo bridge)
- colcon
- Python 3 with PyYAML, NumPy and OpenCV

## Running the simulation

```bash
./sim/run_sim.sh
```

Settings such as the number of robots, colours and ring size are in `sim/config.yaml`.
