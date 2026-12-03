"""Start one bridge and its matching velocity or torque control chain."""
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def build_nodes(context):
    mode = LaunchConfiguration('actuator_mode').perform(context)
    model_name = LaunchConfiguration('model_path').perform(context)
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower()
    if mode not in ('velocity', 'torque'):
        raise RuntimeError('actuator_mode must be velocity or torque')
    if not model_name or not Path(model_name).is_file():
        raise RuntimeError('model_path must name an existing MuJoCo world XML')
    if sim_time not in ('true', 'false'):
        raise RuntimeError('use_sim_time must be true or false')
    if mode == 'torque' and sim_time != 'true':
        raise RuntimeError('torque mode requires use_sim_time=true for encoder timestamps')
    torque_robot = None
    if mode == 'torque':
        # The controller validates this same directly included robot XML.
        world = Path(model_name).resolve()
        includes = [node.get('file') for node in ET.parse(world).getroot().findall('include')]
        candidates = [x for x in includes if x and Path(x).name == 'robot_torque.xml']
        if len(candidates) != 1:
            raise RuntimeError('Torque world must directly include exactly one robot_torque.xml')
        torque_robot = str((world.parent / candidates[0]).resolve())
        if not Path(torque_robot).is_file():
            raise RuntimeError('Included robot_torque.xml does not exist')
    bridge = Node(package='agv_mujoco_bridge', executable='bridge_node', output='screen',
                  parameters=[PathJoinSubstitution([FindPackageShare('agv_mujoco_bridge'),
                                                    'config', 'simulation.yaml']),
                              {'model_path': model_name, 'actuator_mode': mode,
                               'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool),
                               'debug_csv_path': ParameterValue(LaunchConfiguration('debug_csv_path'), value_type=str)}])
    kinematics = Node(package='agv_kinematics', executable='agv_kinematics_node', output='screen',
                      parameters=[PathJoinSubstitution([FindPackageShare('agv_kinematics'),
                                                        'config', 'kinematics.yaml']),
                                  {'geometry_path': PathJoinSubstitution([FindPackageShare('agv_description'),
                                                                          'config', 'robot.yaml']),
                                   'use_sim_time': sim_time == 'true'}])
    nodes = [bridge, kinematics]
    if mode == 'torque':
        nodes.append(Node(package='agv_controller', executable='agv_motor_controller_node', output='screen',
                          parameters=[{'torque_model_path': torque_robot, 'use_sim_time': True,
                                       'debug_pid_samples': ParameterValue(LaunchConfiguration('debug_pid_samples'), value_type=bool),
                                       'pid_config_path': LaunchConfiguration('pid_config_path')}]))
    # A required process exiting tears down the remaining chain; never silently fall back.
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
        EmitEvent(event=Shutdown(reason='Required Phase 05 node exited'))])) for node in nodes]
    return handlers + nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('actuator_mode', default_value='velocity'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('debug_csv_path', default_value=''),
        DeclareLaunchArgument('debug_pid_samples', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('pid_config_path', default_value=PathJoinSubstitution([
            FindPackageShare('agv_controller'), 'config', 'pid.yaml'])),
        OpaqueFunction(function=build_nodes),
    ])
