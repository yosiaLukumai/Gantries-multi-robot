"""frame_saver (lesson 6a): grab ONE image from the overhead camera and save it.

Subscribes to /overhead/camera, converts the ROS image to an OpenCV image with
cv_bridge, prints what the picture is made of, saves it as a PNG and exits.

    ros2 run gantry_nodes frame_saver                                   # -> overhead_frame.png here
    ros2 run gantry_nodes frame_saver --ros-args -p output:=/tmp/a.png  # choose the file
"""
import signal

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

TOPIC = '/overhead/camera'


class FrameSaver(Node):

    def __init__(self):
        super().__init__('frame_saver')
        self.output = self.declare_parameter('output', 'overhead_frame.png').value
        self.bridge = CvBridge()   # converts sensor_msgs/Image <-> OpenCV (NumPy) images
        self.done = False
        self.create_subscription(Image, TOPIC, self.on_image, 10)
        self.get_logger().info(f'Waiting for one image on {TOPIC} ...')

    def on_image(self, msg):
        if self.done:
            return

        # 1. what ROS gave us: a header + a long list of numbers
        self.get_logger().info(
            f'ROS image: {msg.width}x{msg.height}, encoding {msg.encoding}, '
            f'step {msg.step} bytes/row, data {len(msg.data)} numbers')

        # 2. convert to OpenCV. OpenCV stores colours as Blue-Green-Red ("bgr8"), so we ask for that
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 3. now it's a grid: frame[row, column] = [B, G, R]
        rows, cols, channels = frame.shape
        self.get_logger().info(f'OpenCV image: {rows} rows x {cols} columns x {channels} colours')
        b, g, r = frame[rows // 2, cols // 2]
        self.get_logger().info(f'Centre pixel (row {rows // 2}, col {cols // 2}): R={r} G={g} B={b}')

        # 4. save it
        cv2.imwrite(self.output, frame)
        self.get_logger().info(f'Saved {self.output}')
        self.done = True


def main():
    rclpy.init()
    node = FrameSaver()
    try:
        while rclpy.ok() and not node.done:   # spin until one image has been saved
            rclpy.spin_once(node, timeout_sec=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
