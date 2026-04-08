import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import GroupAction


def generate_launch_description():
    pkg_share = get_package_share_directory('puzzlebot_sim')
    urdf_file = os.path.join(pkg_share, 'urdf', 'puzzlebot.urdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'two_robots.rviz')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # ── Robot 1 ──────────────────────────────────────────────────────────
    robot1_group = GroupAction([
        PushRosNamespace('robot1'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': 'robot1/',
            }],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['1.0', '1.0', '0', '0', '0', '0', 'map', 'robot1/base_footprint'],
        ),
    ])

    # ── Robot 2 ──────────────────────────────────────────────────────────
    robot2_group = GroupAction([
        PushRosNamespace('robot2'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': 'robot2/',
            }],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['1.0', '-1.0', '0', '0', '0', '0', 'map', 'robot2/base_footprint'],
        ),
    ])

    # ── RViz ─────────────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
    )

    return LaunchDescription([
        robot1_group,
        robot2_group,
        rviz_node,
    ])