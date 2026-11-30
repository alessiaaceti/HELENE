import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml
import subprocess


def generate_launch_description():
    # Find the directory of the packages dynamically
    hw_desc_pkg = get_package_share_directory('hw_description')
    moveit_cfg_pkg = get_package_share_directory('helene_moveit_config')
    controller_pkg = get_package_share_directory('controller_helene')

    xacro_path = os.path.join(hw_desc_pkg, 'urdf', 'helene_hw.urdf.xacro')
    srdf_path = os.path.join(moveit_cfg_pkg, 'config', 'helene.srdf')
    kinematics_path = os.path.join(moveit_cfg_pkg, 'config', 'kinematics.yaml')
    servo_yaml_path = os.path.join(controller_pkg, 'config', 'servo_params.yaml')

    # Xacro
    robot_description_config = subprocess.check_output(['xacro', xacro_path]).decode('utf-8')
    robot_description = {"robot_description": robot_description_config}

    # SRDF
    with open(srdf_path, 'r') as f:
        robot_description_semantic = {"robot_description_semantic": f.read()}

    # Kinematics
    with open(kinematics_path, 'r') as file:
        kinematics_yaml = yaml.safe_load(file)
    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            servo_yaml_path,
            {'use_sim_time': False}
        ]
    )

    # Convert raw_meas (Vector3 from firmware ESP32) in /force_torque_sensor (WrenchStamped)
    raw_meas_to_wrench_node = Node(
        package='controller_helene',
        executable='raw_meas_to_wrench',
        output='screen',
        parameters=[
            {'sensor_frame_id': 'axis_6'},
            # raw counts per N of the sensor board. The node default is 100 (10x too many N):
            # always pass it explicitly, like helene_real.launch.py does.
            {'scale_factor': 1000.0},
        ]
    )

    # Read /force_torque_sensor and command MoveIt Servo with a twist proportional to the force
    force_servo_teleop_node = Node(
        package='controller_helene',
        executable='helene_force_servo_teleop',
        output='screen',
        parameters=[
            {'sensor_frame': 'axis_6'},
            {'command_frame': 'base_link'},
        ]
    )

    # Safety gate: the only publisher of /servo_node/delta_twist_cmds and
    # /helene_velocity_controller/commands; it starts LOCKED until the monitor heartbeat arms it.
    safety_gate_node = Node(
        package='controller_helene',
        executable='safety_gate_node',
        name='safety_gate',
        output='screen',
    )
    # UNSAFE test aid (checks nothing), off by default
    mock_monitor_node = Node(
        package='controller_helene',
        executable='mock_safety_monitor',
        name='mock_safety_monitor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('mock_monitor')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mock_monitor', default_value='false'),
        safety_gate_node,
        mock_monitor_node,
        servo_node,
        raw_meas_to_wrench_node,
        force_servo_teleop_node,
    ])