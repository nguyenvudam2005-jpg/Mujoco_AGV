"""One owner for MuJoCo; separate kinematics, motor, odometry, pose and UI nodes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = LaunchConfiguration('model_path')
    pid = LaunchConfiguration('pid_config_path')
    robot = LaunchConfiguration('robot_torque_path')
    nodes = [
        Node(package='agv_mujoco_bridge', executable='bridge_node', output='screen',
             parameters=[{'model_path': model, 'actuator_mode': 'torque',
                          'viewer_fps': ParameterValue(LaunchConfiguration('viewer_fps'), value_type=int),
                          'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool)}]),
        Node(package='agv_controller', executable='agv_motor_controller_node', output='screen',
             parameters=[{'pid_config_path': pid, 'torque_model_path': robot, 'use_sim_time': True}]),
        Node(package='agv_kinematics', executable='agv_kinematics_node', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='agv_odometry', executable='odometry_node.py', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='agv_controller', executable='pose_controller_node.py', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='agv_trajectory', executable='control_center', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('agv_bringup'), 'config', 'settling.yaml']),
                         {'use_sim_time': True}]),
    ]
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node,
                on_exit=[EmitEvent(event=Shutdown(reason='Required AGV node exited'))])) for node in nodes]
    return LaunchDescription([
        DeclareLaunchArgument('model_path'), DeclareLaunchArgument('pid_config_path'),
        DeclareLaunchArgument('robot_torque_path'), DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('viewer_fps', default_value='20'),
        *handlers, *nodes,
    ])
