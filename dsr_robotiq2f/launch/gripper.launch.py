from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('dsr_robotiq2f')
    cfg = PathJoinSubstitution([share, 'config', LaunchConfiguration('config')])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='gripper.yaml',
                              description='gripper.yaml (2F-85) or hande.yaml (Hand-E)'),
        DeclareLaunchArgument('auto_activate', default_value='false'),
        Node(package='dsr_robotiq2f', executable='gripper_node', name='gripper',
             namespace='', output='screen',
             parameters=[cfg, {'auto_activate': LaunchConfiguration('auto_activate')}]),
    ])
