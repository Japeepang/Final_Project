"""Select a robot and the initial control mode."""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='ur5e', choices=['ur5e', 'panda']),
        DeclareLaunchArgument('mode', default_value='manual', choices=['manual', 'auto']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('controls', default_value=LaunchConfiguration('rviz')),
        # Resolve the model after ROS has read the command-line arguments.
        OpaqueFunction(function=launch_robot),
    ])


def launch_robot(context):
    model = LaunchConfiguration('model').perform(context)
    demo = Path(get_package_share_directory('arm_demo'))
    if model == 'panda':
        panda = Path(get_package_share_directory('moveit_resources_panda_description'))
        xml = (panda / 'urdf/panda.urdf').read_text()
        view = 'panda.rviz'
    else:
        ur = Path(get_package_share_directory('ur_description'))
        xml = xacro.process_file(str(ur / 'urdf/ur.urdf.xacro'),
                                 mappings={'name': 'ur', 'ur_type': 'ur5e'}).toxml()
        view = 'arm.rviz'

    description = {'robot_description': ParameterValue(xml, value_type=str)}
    mode = LaunchConfiguration('mode').perform(context)
    return [
        # Convert angles into TF transforms for each link.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description]),
        Node(package='arm_demo', executable='pick_place.py', output='screen',
             parameters=[description, {'model': model, 'mode': mode,
                                       'controls': LaunchConfiguration('controls')}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(demo / 'config' / view)]),
    ]
