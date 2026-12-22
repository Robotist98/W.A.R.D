from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def preview_model(model):
    """Insert two virtual inspection axes without changing the fixed CAD file."""
    robot = ET.fromstring(model)
    placement = robot.find("joint[@name='cad_placement']")
    placement.find('parent').set('link', 'preview_cradle')
    # Rotate about the middle of the display envelope. Cancel the offset at zero.
    origin = placement.find('origin')
    x, y, z = map(float, origin.get('xyz').split())
    origin.set('xyz', f'{x} {y} {z - 0.34}')
    robot.extend(ET.fromstring("""
    <preview>
      <link name="preview_table"/>
      <link name="preview_cradle"/>
      <joint name="preview_yaw" type="continuous">
        <parent link="base_link"/><child link="preview_table"/>
        <origin xyz="0 0 0.34"/><axis xyz="0 0 1"/>
      </joint>
      <joint name="preview_tilt" type="revolute">
        <parent link="preview_table"/><child link="preview_cradle"/>
        <axis xyz="0 1 0"/>
        <limit lower="-0.523599" upper="0.523599" effort="1" velocity="1"/>
      </joint>
    </preview>"""))
    return ET.tostring(robot, encoding='unicode')


def create_nodes(context):
    share = Path(get_package_share_directory('ward_description'))
    mode = LaunchConfiguration('model').perform(context)
    demo = mode == 'demo'
    model = (share / 'urdf' / ('demo.urdf' if demo else 'ward.urdf')).read_text()
    transforms = [('/tf', '/simulation/tf'), ('/tf_static', '/simulation/tf_static')]
    synthetic = [
        Node(package='ward_simulation', executable='simulation_node', namespace='simulation'),
        Node(package='ward_diagnostics', executable='diagnostics_node', namespace='simulation',
             parameters=[{'watch_camera': False, 'can_interface': 'simulation'}]),
    ]
    nodes = synthetic if demo else []
    if mode == 'preview':
        model = preview_model(model)
        nodes.append(Node(package='ward_simulation', executable='pose_panel',
                          namespace='simulation', output='screen'))
    return nodes + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace='simulation', parameters=[{'robot_description': model}],
             remappings=transforms),
        Node(package='rviz2', executable='rviz2', namespace='simulation',
             arguments=['-d', str(share / 'rviz/ward.rviz')], remappings=transforms,
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='cad', choices=['cad', 'preview', 'demo'],
                              description='Fixed CAD, interactive inspection or synthetic demo'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=create_nodes),
    ])
