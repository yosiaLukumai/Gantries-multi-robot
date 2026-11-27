"""color_mask (lesson 6b): which pixels are robot A's colour?

For every camera image:
  1. ROS image -> OpenCV image (cv_bridge), as in frame_saver
  2. BGR -> HSV, so "what colour" is ONE number: the hue
  3. keep pixels whose hue is close to the robot's hue AND that are coloured enough
     (saturation) and bright enough (value)  ->  a black/white mask
  4. publish the mask on /vision/mask so you can look at it in rqt_image_view

The robot's hue comes from sim/models/gantry/robots.json (hue_deg).

    ros2 run gantry_nodes color_mask                          # robot A
    ros2 run gantry_nodes color_mask --ros-args -p robot:=B   # robot B
    ros2 run rqt_image_view rqt_image_view /vision/mask       # look at the mask
"""
import json
import signal
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

CAMERA = '/overhead/camera'
MASK = '/vision/mask'


def find_robots_file():
    for base in (Path.cwd(), Path.cwd().parent):
        candidate = base / 'sim' / 'models' / 'gantry' / 'robots.json'
        if candidate.exists():
            return candidate
    return None


class ColorMask(Node):

    def __init__(self):
        super().__init__('color_mask')

        # --- settings (ROS parameters, changeable with --ros-args -p name:=value) ---
        label = self.declare_parameter('robot', 'A').value
        self.hue_tol = self.declare_parameter('hue_tolerance', 10).value  # +/- OpenCV hue units (1 unit = 2 deg)
        self.sat_min = self.declare_parameter('sat_min', 25).value        # 0-255: below = grey (floor, rail, legs)
        self.val_min = self.declare_parameter('val_min', 40).value        # 0-255: below = too dark to trust
        path = self.declare_parameter('robots_file', '').value
        path = Path(path) if path else find_robots_file()
        if path is None or not path.exists():
            raise SystemExit('robots.json not found. Run from the Gantry or ros_ws folder, or add '
                             '--ros-args -p robots_file:=/path/to/sim/models/gantry/robots.json')

        robots = {r['label']: r for r in json.loads(path.read_text())['robots']}
        if label not in robots:
            raise SystemExit(f"robot '{label}' not in robots.json (have {', '.join(robots)})")
        self.label = label
        # robots.json has hue in degrees (0-360); OpenCV uses 0-179, i.e. degrees / 2
        self.hue = round(robots[label]['hue_deg'] / 2)

        self.bridge = CvBridge()
        self.last_count = 0
        self.create_subscription(Image, CAMERA, self.on_image, 10)
        self.mask_pub = self.create_publisher(Image, MASK, 10)
        self.create_timer(1.0, self.report)
        self.get_logger().info(
            f'Robot {label}: hue {robots[label]["hue_deg"]} deg = {self.hue} in OpenCV, '
            f'keeping hue {self.hue - self.hue_tol}..{self.hue + self.hue_tol}, '
            f'saturation >= {self.sat_min}, value >= {self.val_min}. Mask on {MASK}')

    def on_image(self, msg):
        # 1. ROS -> OpenCV (Blue, Green, Red)
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 2. BGR -> HSV:  H = which colour (0-179), S = how colourful (0-255), V = how bright (0-255)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 3. the mask: 255 (white) where all three are inside the range, 0 (black) elsewhere
        lo, hi = self.hue - self.hue_tol, self.hue + self.hue_tol
        if lo >= 0 and hi <= 179:
            mask = cv2.inRange(hsv, (lo, self.sat_min, self.val_min), (hi, 255, 255))
        else:
            # hue is a circle too (179 is next to 0, both red): take the two pieces and join them
            mask = (cv2.inRange(hsv, (lo % 180, self.sat_min, self.val_min), (179, 255, 255)) |
                    cv2.inRange(hsv, (0, self.sat_min, self.val_min), (hi % 180, 255, 255)))

        self.last_count = cv2.countNonZero(mask)

        # 4. publish the mask as a black/white image ("mono8" = 1 number per pixel)
        out = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
        out.header = msg.header          # same timestamp + camera as the original picture
        self.mask_pub.publish(out)

    def report(self):
        self.get_logger().info(f'Robot {self.label}: {self.last_count} pixels in the mask')


def main():
    rclpy.init()
    node = ColorMask()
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
