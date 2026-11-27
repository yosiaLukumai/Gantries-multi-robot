"""ROS side of the gantry sim: bridges + our nodes. Start Gazebo first with ./sim/run_sim.sh

    ros2 launch gantry_nodes ros.launch.py                  # bridges + angle_printer
    ros2 launch gantry_nodes ros.launch.py viewer:=true     # + a window showing the overhead camera
    ros2 launch gantry_nodes ros.launch.py tracker:=true    # + robot_tracker and a window with what it sees
    ros2 launch gantry_nodes ros.launch.py printer:=false   # bridges only

What it starts:
  1. one ros_gz bridge for:
       - speed command of EVERY robot   /gantry/carriage_<i>/cmd_vel   ROS 2 -> Gazebo  ( ] )
       - joint states                   /world/gantry_ring/model/gantry/joint_state   Gazebo -> ROS 2  ( [ )
       - overhead camera images         /overhead/camera               Gazebo -> ROS 2  ( [ )
  2. angle_printer (prints theta, x, y of every robot once per second)
  3. (viewer:=true) rqt_image_view showing /overhead/camera
  4. (tracker:=true) robot_tracker + rqt_image_view showing /vision/debug

The robot count comes from sim/models/gantry/robots.json (written by run_sim.sh from
config.yaml), so change config.yaml, relaunch Gazebo, then relaunch this.
Run it from the Gantry or ros_ws folder, or pass robots_file:=/path/to/robots.json
"""
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

JOINT_STATE = '/world/gantry_ring/model/gantry/joint_state'
CAMERA = '/overhead/camera'


def find_robots_file():
    for base in (Path.cwd(), Path.cwd().parent):
        candidate = base / 'sim' / 'models' / 'gantry' / 'robots.json'
        if candidate.exists():
            return candidate
    return None


def make_nodes(context):
    # --- which robots exist? read robots.json ---
    given = LaunchConfiguration('robots_file').perform(context)
    path = Path(given) if given else find_robots_file()
    if path is None or not path.exists():
        raise RuntimeError('robots.json not found: run from the Gantry or ros_ws folder, '
                           'or add robots_file:=/path/to/sim/models/gantry/robots.json')
    robots = json.loads(path.read_text())['robots']

    # --- the bridge: one argument per topic, same format as typing it by hand ---
    topics = [f"{r['cmd_topic']}@std_msgs/msg/Float64]gz.msgs.Double" for r in robots]
    topics.append(f'{JOINT_STATE}@sensor_msgs/msg/JointState[gz.msgs.Model')
    topics.append(f'{CAMERA}@sensor_msgs/msg/Image[gz.msgs.Image')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gantry_bridge',
        arguments=topics,
        output='screen',
    )

    printer = Node(
        package='gantry_nodes',
        executable='angle_printer',
        parameters=[{'robots_file': str(path)}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('printer')),
    )

    # image window. prefix = run it with the system Python (it has PyQt5; pyenv's python may not)
    viewer = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        arguments=[CAMERA],
        prefix='/usr/bin/python3',
        condition=IfCondition(LaunchConfiguration('viewer')),
    )

    tracker = Node(
        package='gantry_nodes',
        executable='robot_tracker',
        parameters=[{'robots_file': str(path)}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('tracker')),
    )
    tracker_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='tracker_view',
        arguments=['/vision/debug'],
        prefix='/usr/bin/python3',
        condition=IfCondition(LaunchConfiguration('tracker')),
    )
    return [bridge, printer, viewer, tracker, tracker_view]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('printer', default_value='true',
                              description='also start angle_printer'),
        DeclareLaunchArgument('viewer', default_value='false',
                              description='open a window showing the overhead camera'),
        DeclareLaunchArgument('tracker', default_value='false',
                              description='start robot_tracker and a window showing /vision/debug'),
        DeclareLaunchArgument('robots_file', default_value='',
                              description='path to sim/models/gantry/robots.json (found automatically if empty)'),
        OpaqueFunction(function=make_nodes),
    ])
