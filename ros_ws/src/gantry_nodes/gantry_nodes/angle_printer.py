"""angle_printer: where is every robot on the ring?

Subscribes to the joint states bridged from Gazebo and, once per second, prints for
each robot its angle on the ring (theta) and its x, y position - the same 9 steps
we did by hand in lesson 3:

    theta = wrap(start_angle + q)        q = joint angle from Gazebo
    x = R * cos(theta)
    y = R * sin(theta)

Robot names, start angles and the ring radius come from sim/models/gantry/robots.json
(written by the sim every launch). Run it from the Gantry folder or the ros_ws
folder, or give the path:  --ros-args -p robots_file:=/path/to/robots.json
"""
import json
import math
import signal
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

TOPIC = '/world/gantry_ring/model/gantry/joint_state'


def wrap_deg(angle):
    """Any angle -> the same spot in [-180, 180) degrees (removes whole laps)."""
    return (angle + 180.0) % 360.0 - 180.0


def find_robots_file():
    """Look for robots.json from the folder you started the node in."""
    for base in (Path.cwd(), Path.cwd().parent):
        candidate = base / 'sim' / 'models' / 'gantry' / 'robots.json'
        if candidate.exists():
            return candidate
    return None


class AnglePrinter(Node):

    def __init__(self):
        super().__init__('angle_printer')

        # --- settings: which robots exist, where they started, ring radius ---
        path = self.declare_parameter('robots_file', '').value
        path = Path(path) if path else find_robots_file()
        if path is None or not path.exists():
            raise SystemExit('robots.json not found. Run from the Gantry folder, or add '
                             '--ros-args -p robots_file:=/path/to/sim/models/gantry/robots.json')
        info = json.loads(path.read_text())
        self.radius = info['ring_radius']
        self.robots = info['robots']   # list of {label, joint, start_angle_deg, ...}

        # --- ROS: subscriber (fast, saves newest message) + timer (slow, prints) ---
        self.latest = None
        self.create_subscription(JointState, TOPIC, self.on_joint_state, 10)
        self.create_timer(1.0, self.print_angles)

        labels = ', '.join(r['label'] for r in self.robots)
        self.get_logger().info(f'{len(self.robots)} robots ({labels}), ring radius {self.radius} m')
        self.get_logger().info(f'Listening on {TOPIC}')

    def on_joint_state(self, msg):
        self.latest = msg

    def print_angles(self):
        if self.latest is None:
            self.get_logger().info('No joint state yet - is Gazebo + the joint state bridge running?')
            return

        # joint name -> joint angle q, e.g. {'carriage_1_joint': 139.37, ...}
        q_by_joint = dict(zip(self.latest.name, self.latest.position))

        lines = []
        for robot in self.robots:
            q = q_by_joint.get(robot['joint'])
            if q is None:
                lines.append(f"  {robot['label']}: (not in joint state)")
                continue
            theta = wrap_deg(robot['start_angle_deg'] + math.degrees(q))   # steps 3-7
            x = self.radius * math.cos(math.radians(theta))                 # step 8
            y = self.radius * math.sin(math.radians(theta))                 # step 9
            lines.append(f"  {robot['label']}: theta = {theta:7.1f} deg   "
                         f"x = {x:+.3f} m   y = {y:+.3f} m   (q = {q:.3f} rad)")

        self.get_logger().info('\n' + '\n'.join(lines))


def main():
    rclpy.init()
    node = AnglePrinter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C: stop quietly
    finally:
        # ros2 launch forwards a second Ctrl+C; ignore it while we clean up
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
