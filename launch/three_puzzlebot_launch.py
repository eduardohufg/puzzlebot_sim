import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import GroupAction


def generate_launch_description():
    pkg_share   = get_package_share_directory('puzzlebot_sim')
    urdf_file   = os.path.join(pkg_share, 'urdf', 'puzzlebot.urdf')
    rviz_config = os.path.join(pkg_share, 'rviz', '3_robots.rviz')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    def robot_group(name, x, y, yaw=0.0):
        fx, fy, fyaw = float(x), float(y), float(yaw)
        return GroupAction([
            PushRosNamespace(name),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{
                    'robot_description': robot_description,
                    'frame_prefix':      f'{name}/',
                }],
            ),
            # map→odom en el origen — sin offset
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='map_to_odom',
                arguments=['0', '0', '0', '0', '0', '0', 'map', f'{name}/odom'],
            ),
            # La odometría arranca en la posición real — eso coloca al robot
            # en el lugar correcto del mapa desde el primer mensaje
            Node(
                package='puzzlebot_sim',
                executable='robot_odom',
                name='robot_odom',
                parameters=[{
                    'wheel_radius':     0.05,
                    'wheel_separation': 0.18,
                    'robot_name':       name,
                    'init_x':           fx,
                    'init_y':           fy,
                    'init_yaw':         fyaw,
                }],
            ),
        ])

    return LaunchDescription([
        robot_group('robot1',  1.0,  1.0),
        robot_group('robot2',  1.0, -1.0),
        robot_group('robot3', -1.0, -1.0),

        # Una sola instancia del VPF, sin namespace
        Node(
            package='puzzlebot_sim',
            executable='vpf',
            name='vpf_controller',
            output='screen',
            parameters=[{
                'k_att':        0.5,
                'k_rep':        0.4,
                'd_influence':  1.2,
                'd_stop':       0.45,
                'v_max':        0.3,
                'omega_max':    1.2,
                'k_ang':        1.5,
                'dt':           0.1,
                'warmup_msgs':  15,
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
        ),
    ])