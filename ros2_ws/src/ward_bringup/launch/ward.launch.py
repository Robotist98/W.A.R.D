from launch.substitutions import NotEqualsSubstitution
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    defaults = dict(source='0', camera='true', perception='false',
                    model_path='', can_interface='',
                    config=PathJoinSubstitution([
                        FindPackageShare('ward_bringup'), 'config', 'params.yaml']))
    actions = [DeclareLaunchArgument(key, default_value=value)
               for key, value in defaults.items()]

    def start(name, argument=None, condition=None):
        params = [LaunchConfiguration('config')]
        if argument:
            params.append({argument: ParameterValue(
                LaunchConfiguration(argument), value_type=str)})
        actions.append(Node(
            package='ward_' + name, executable=name + '_node', output='screen',
            parameters=params, condition=IfCondition(condition) if condition is not None else None))

    start('camera', 'source', LaunchConfiguration('camera'))
    start('perception', 'model_path', LaunchConfiguration('perception'))
    start('visualisation')
    start('hardware', 'can_interface', NotEqualsSubstitution(LaunchConfiguration('can_interface'), ''))
    start('diagnostics', 'can_interface')
    return LaunchDescription(actions)
