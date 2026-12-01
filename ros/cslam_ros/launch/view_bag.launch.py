"""Play a ROS 2 bag and show its image topics in rviz2.

    ros2 launch cslam_ros view_bag.launch.py bag:=/data/MH_01_easy
    ros2 launch cslam_ros view_bag.launch.py bag:=/data/my_bag \
        image_topics:="/cam0/image_raw /cam1/image_raw" rate:=0.5 loop:=true

Arguments:
    bag           bag folder (or file) to play; empty = only rviz2 (e.g. for a live camera).
                  A ROS 1 bag (file.bag) is converted once to a ROS 2 bag in file_ros2/ and that is played.
    image_topics  space-separated image topics, one rviz2 Image display each
    rate          playback rate
    loop          replay the bag when it ends
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def image_display(topic):
    return {
        'Class': 'rviz_default_plugins/Image',
        'Enabled': True,
        'Name': topic,
        'Normalize Range': True,
        'Median window': 5,
        'Min Value': 0,
        'Max Value': 1,
        'Topic': {
            'Value': topic,
            'Depth': 5,
            'History Policy': 'Keep Last',
            # Best effort is compatible with both reliable and best-effort publishers.
            'Reliability Policy': 'Best Effort',
            'Durability Policy': 'Volatile',
        },
        'Value': True,
    }


def launch_setup(context):
    bag = LaunchConfiguration('bag').perform(context)
    topics = LaunchConfiguration('image_topics').perform(context).split()
    rate = LaunchConfiguration('rate').perform(context)
    loop = LaunchConfiguration('loop').perform(context).lower() in ('1', 'true', 'yes')

    # rviz2 config: base layout + one Image display per topic
    base = os.path.join(get_package_share_directory('cslam_ros'), 'rviz', 'images.rviz')
    with open(base) as f:
        config = yaml.safe_load(f)
    config['Visualization Manager']['Displays'] += [image_display(t) for t in topics]
    rviz_file = os.path.join(tempfile.mkdtemp(prefix='cslam_rviz_'), 'images.rviz')
    with open(rviz_file, 'w') as f:
        yaml.safe_dump(config, f, sort_keys=False)

    actions = [Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
                    output='screen')]
    if not bag:
        return actions

    convert = None
    if bag.endswith('.bag') and os.path.isfile(bag):
        # ROS 1 bag: ros2 bag play cannot read it. Convert it once to a ROS 2
        # bag (mcap) next to it, e.g. MH_01_easy.bag -> MH_01_easy_ros2/.
        ros2_bag = bag[:-len('.bag')] + '_ros2'
        if os.path.exists(ros2_bag) and not os.path.isfile(os.path.join(ros2_bag, 'metadata.yaml')):
            return actions + [LogInfo(
                msg=f'{ros2_bag} exists but is not a ROS 2 bag (interrupted conversion?): '
                    'delete it to convert the bag again.')]
        if not os.path.exists(ros2_bag):
            convert = ExecuteProcess(
                cmd=['rosbags-convert', '--src', bag, '--dst', ros2_bag, '--dst-storage', 'mcap'],
                output='screen')
        bag = ros2_bag

    cmd = ['ros2', 'bag', 'play', bag, '--rate', rate]
    if loop:
        cmd.append('--loop')
    play = ExecuteProcess(cmd=cmd, output='screen')

    if convert is None:
        actions.append(play)
    else:
        actions += [
            LogInfo(msg=f'Converting the ROS 1 bag to ROS 2 in {bag} (only the first time)...'),
            convert,
            RegisterEventHandler(OnProcessExit(
                target_action=convert,
                on_exit=lambda event, _: [play] if event.returncode == 0 else
                [LogInfo(msg='Bag conversion failed (see the errors above).')])),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value='', description='bag to play (empty: rviz2 only)'),
        DeclareLaunchArgument('image_topics', default_value='/cam0/image_raw /cam1/image_raw',
                              description='space-separated image topics to show'),
        DeclareLaunchArgument('rate', default_value='1.0', description='playback rate'),
        DeclareLaunchArgument('loop', default_value='false', description='replay the bag when it ends'),
        OpaqueFunction(function=launch_setup),
    ])
