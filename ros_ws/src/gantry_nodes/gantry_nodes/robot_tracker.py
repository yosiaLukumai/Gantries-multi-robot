"""robot_tracker (lesson 6c): find EVERY robot in the overhead camera, live.

For every camera image, for each robot in robots.json:
  1. colour mask (same as color_mask: hue window + saturation + brightness)
  2. biggest blob in the mask = the robot (small specks are ignored)
  3. its outline (contour) and its centre (centroid), in pixels

Publishes (look at them with rqt_image_view):
  /vision/debug   the camera picture with every robot's outline, centre, label and trail drawn on it
  /vision/mask    all robot masks in one picture, each robot painted in its own colour

    ros2 run gantry_nodes robot_tracker
    ros2 launch gantry_nodes ros.launch.py tracker:=true     # bridges + tracker + debug window
"""
import json
import signal
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

CAMERA = '/overhead/camera'


def find_robots_file():
    for base in (Path.cwd(), Path.cwd().parent):
        candidate = base / 'sim' / 'models' / 'gantry' / 'robots.json'
        if candidate.exists():
            return candidate
    return None


def hue_mask(hsv, hue, tol, sat_min, val_min):
    """White where the pixel is this hue (+/- tol), colourful and bright enough. Handles the 179 -> 0 wrap."""
    lo, hi = hue - tol, hue + tol
    if lo >= 0 and hi <= 179:
        return cv2.inRange(hsv, (lo, sat_min, val_min), (hi, 255, 255))
    return (cv2.inRange(hsv, (lo % 180, sat_min, val_min), (179, 255, 255)) |
            cv2.inRange(hsv, (0, sat_min, val_min), (hi % 180, 255, 255)))


class RobotTracker(Node):

    def __init__(self):
        super().__init__('robot_tracker')

        self.hue_tol = self.declare_parameter('hue_tolerance', 10).value
        self.sat_min = self.declare_parameter('sat_min', 25).value
        self.val_min = self.declare_parameter('val_min', 40).value
        self.min_area = self.declare_parameter('min_area', 500).value     # pixels: smaller blobs = noise
        trail_len = self.declare_parameter('trail_length', 300).value     # how many past centres to draw
        path = self.declare_parameter('robots_file', '').value
        path = Path(path) if path else find_robots_file()
        if path is None or not path.exists():
            raise SystemExit('robots.json not found. Run from the Gantry or ros_ws folder, or add '
                             '--ros-args -p robots_file:=/path/to/sim/models/gantry/robots.json')

        self.robots = []
        for r in json.loads(path.read_text())['robots']:
            red, green, blue = r['rgb']                                    # 0-1, from the sim
            self.robots.append({
                'label': r['label'],
                'hue': round(r['hue_deg'] / 2),                            # OpenCV hue 0-179
                'paint': (int(blue * 255), int(green * 255), int(red * 255)),          # BGR, for the mask
                'ink': (int(blue * 150), int(green * 150), int(red * 150)),            # darker, for drawing
                'trail': deque(maxlen=trail_len),
                'seen': None,                                              # (cx, cy, area) or None
            })

        self.bridge = CvBridge()
        self.create_subscription(Image, CAMERA, self.on_image, 10)
        self.debug_pub = self.create_publisher(Image, '/vision/debug', 10)
        self.mask_pub = self.create_publisher(Image, '/vision/mask', 10)
        self.create_timer(1.0, self.report)
        labels = ', '.join(f"{r['label']} (hue {r['hue']})" for r in self.robots)
        self.get_logger().info(f'Tracking {labels}. Publishing /vision/debug and /vision/mask')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        height, width = frame.shape[:2]
        centre = (width // 2, height // 2)

        debug = frame.copy()                                   # we draw on a copy, keep the original clean
        colour_mask = np.zeros_like(frame)                     # black picture, robots painted in

        for robot in self.robots:
            mask = hue_mask(hsv, robot['hue'], self.hue_tol, self.sat_min, self.val_min)
            colour_mask[mask > 0] = robot['paint']

            # outlines of every white area in the mask; keep the biggest one
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            blob = max(contours, key=cv2.contourArea) if contours else None
            area = cv2.contourArea(blob) if blob is not None else 0
            if area < self.min_area:
                robot['seen'] = None
                continue

            # centre of the blob from its "moments" (average x and average y of its pixels)
            m = cv2.moments(blob)
            cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
            robot['seen'] = (cx, cy, area)
            robot['trail'].append((int(cx), int(cy)))

            # --- draw ---
            ink, point = robot['ink'], (int(cx), int(cy))
            cv2.line(debug, centre, point, ink, 1, cv2.LINE_AA)                       # centre -> robot
            cv2.drawContours(debug, [blob], -1, ink, 2, cv2.LINE_AA)                  # its shape
            cv2.circle(debug, point, 5, ink, -1, cv2.LINE_AA)                         # its centre
            cv2.putText(debug, robot['label'], (point[0] + 10, point[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, ink, 2, cv2.LINE_AA)

        # trails last, thin, so the circle they travel shows up
        for robot in self.robots:
            if len(robot['trail']) > 1:
                pts = np.array(robot['trail'], dtype=np.int32).reshape(-1, 1, 2)
                cv2.polylines(debug, [pts], False, robot['ink'], 1, cv2.LINE_AA)

        cv2.drawMarker(debug, centre, (60, 60, 60), cv2.MARKER_CROSS, 20, 2)
        text = '   '.join(f"{r['label']} ({r['seen'][0]:.0f},{r['seen'][1]:.0f})" if r['seen']
                          else f"{r['label']} not seen" for r in self.robots)
        cv2.putText(debug, text, (10, height - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (40, 40, 40), 2, cv2.LINE_AA)

        for image, pub in ((debug, self.debug_pub), (colour_mask, self.mask_pub)):
            out = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
            out.header = msg.header
            pub.publish(out)

    def report(self):
        parts = []
        for r in self.robots:
            if r['seen']:
                cx, cy, area = r['seen']
                parts.append(f"{r['label']}: pixel ({cx:.1f}, {cy:.1f}) area {area:.0f}")
            else:
                parts.append(f"{r['label']}: not seen")
        self.get_logger().info('   '.join(parts))


def main():
    rclpy.init()
    node = RobotTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
