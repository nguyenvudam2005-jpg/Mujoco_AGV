from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'model_path', default_value='',
            description='Absolute path to the MuJoCo world.xml and its assets',
        ),
        DeclareLaunchArgument('actuator_mode', default_value='velocity'),
        DeclareLaunchArgument('headless', default_value='true'),
        Node(
            package='agv_mujoco_bridge',
            executable='bridge_node',
            name='agv_mujoco_bridge',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('agv_mujoco_bridge'), 'config', 'simulation.yaml',
                ]),
                {'model_path': LaunchConfiguration('model_path'),
                 'actuator_mode': LaunchConfiguration('actuator_mode'),
                 'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool)},
            ],
        ),
    ])
