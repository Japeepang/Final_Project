"""Select the robot model and give either the sliders or Python control."""
from math import radians
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, EqualsSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='ur5e', choices=['ur5e', 'panda']),
        DeclareLaunchArgument('mode', default_value='manual', choices=['manual', 'auto']),
        DeclareLaunchArgument('rviz', default_value='true'),
        # Resolve the model after ROS has read the command-line arguments.
        OpaqueFunction(function=launch_robot),
    ])


def launch_robot(context):
    model = LaunchConfiguration('model').perform(context)
    demo = Path(get_package_share_directory('arm_demo'))
    sliders = {}
    if model == 'panda':
        panda = Path(get_package_share_directory('moveit_resources_panda_description'))
        xml = (panda / 'urdf/panda.urdf').read_text()
        view = 'panda.rviz'
        # Start with a bent elbow and open fingers so the claw is easy to see.
        sliders = {'zeros.panda_joint2': radians(-6), 'zeros.panda_joint4': radians(-130),
                   'zeros.panda_joint6': radians(124), 'zeros.panda_joint7': radians(45),
                   'zeros.panda_finger_joint1': 0.04}
    else:
        ur = Path(get_package_share_directory('ur_description'))
        xml = xacro.process_file(str(ur / 'urdf/ur.urdf.xacro'),
                                 mappings={'name': 'ur', 'ur_type': 'ur5e'}).toxml()
        view = 'arm.rviz'

    description = {'robot_description': ParameterValue(xml, value_type=str)}
    manual = EqualsSubstitution(LaunchConfiguration('mode'), 'manual')
    return [
        # Convert angles into TF transforms for each link.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description]),
        # Avoid two publishers competing for /joint_states.
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[sliders], condition=IfCondition(manual)),
        Node(package='arm_demo', executable='pick_place.py', parameters=[description, {'model': model}],
             condition=UnlessCondition(manual), output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(demo / 'config' / view)]),
    ]
