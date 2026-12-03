from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    geometry = PathJoinSubstitution([
        FindPackageShare('agv_description'), 'config', 'robot.yaml',
    ])
    config = PathJoinSubstitution([
        FindPackageShare('agv_kinematics'), 'config', 'kinematics.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('geometry_path', default_value=geometry),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='agv_kinematics', executable='agv_kinematics_node',
            name='agv_kinematics_node', output='screen',
            parameters=[config, {
                'geometry_path': LaunchConfiguration('geometry_path'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
