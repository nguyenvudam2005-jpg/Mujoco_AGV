from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('torque_model_path', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('pid_config_path', default_value=PathJoinSubstitution([
            FindPackageShare('agv_controller'), 'config', 'pid.yaml'])),
        DeclareLaunchArgument('robot_config_path', default_value=PathJoinSubstitution([
            FindPackageShare('agv_description'), 'config', 'robot.yaml'])),
        Node(
            package='agv_controller', executable='agv_motor_controller_node',
            output='screen', parameters=[{
                'torque_model_path': LaunchConfiguration('torque_model_path'),
                'pid_config_path': LaunchConfiguration('pid_config_path'),
                'robot_config_path': LaunchConfiguration('robot_config_path'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
