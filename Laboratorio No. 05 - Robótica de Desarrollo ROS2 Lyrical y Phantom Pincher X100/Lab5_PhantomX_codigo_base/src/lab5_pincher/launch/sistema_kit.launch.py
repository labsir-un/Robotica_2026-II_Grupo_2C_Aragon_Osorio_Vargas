"""Robot real con el controlador del curso y el modelo del repo KIT en RViz.

- pincher_controller (pincher_control): habla con los AX-12A y publica /joint_states.
- kit_joint_states (lab5_pincher): traduce esos estados a los nombres del URDF del KIT.
- robot_state_publisher con phantomx_pincher.urdf del KIT y RViz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    kit = get_package_share_directory('phantomx_pincher_description')
    with open(os.path.join(kit, 'urdf', 'phantomx_pincher.urdf')) as f:
        urdf = f.read()
    rviz = os.path.join(get_package_share_directory('lab5_pincher'), 'rviz', 'kit.rviz')

    def arg(nombre, tipo):
        return ParameterValue(LaunchConfiguration(nombre), value_type=tipo)

    return LaunchDescription([
        DeclareLaunchArgument('motor_model', default_value='ax12a'),
        DeclareLaunchArgument('use_hardware', default_value='true'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baudrate', default_value='1000000'),
        DeclareLaunchArgument('start_gui', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        Node(
            package='pincher_control', executable='control_servo', name='pincher_controller',
            output='screen',
            parameters=[{
                'motor_model': LaunchConfiguration('motor_model'),
                'use_hardware': arg('use_hardware', bool),
                'port': LaunchConfiguration('port'),
                'baudrate': arg('baudrate', int),
            }],
        ),
        Node(package='lab5_pincher', executable='kit_joint_states', output='screen'),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[{'robot_description': urdf}],
            remappings=[('joint_states', '/kit/joint_states')],
        ),
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', rviz], output='screen',
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
        Node(
            package='pincher_control', executable='pincher_gui', name='pincher_gui', output='screen',
            condition=IfCondition(LaunchConfiguration('start_gui')),
        ),
    ])
