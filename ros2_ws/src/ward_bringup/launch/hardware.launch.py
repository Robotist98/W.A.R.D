from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    interface = ParameterValue(LaunchConfiguration('can_interface'), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('ward_bringup'), 'config', 'params.yaml'])),
        Node(package='ward_hardware', executable='hardware_node',
             parameters=[{'can_interface': interface}], output='screen'),
        Node(package='ward_diagnostics', executable='diagnostics_node',
             parameters=[LaunchConfiguration('config'),
                         {'watch_camera': False, 'can_interface': interface}]),
    ])
