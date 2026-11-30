import os
import sys
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.event_handlers import OnProcessExit


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    pkg_hw_description = get_package_share_directory('hw_description')
    pkg_controller_helene = get_package_share_directory('controller_helene')
    pkg_helene_moveit_config = get_package_share_directory('helene_moveit_config')
    
    xacro_file = os.path.join(pkg_hw_description, 'urdf', 'helene_hw.urdf.xacro')
    srdf_file = os.path.join(pkg_helene_moveit_config, 'config', 'helene.srdf')
    with open(srdf_file, 'r') as f:
        robot_description_semantic_config = f.read()
    
    # Real robot parameters
    sim_time_param = {'use_sim_time': False}
    use_mock_hardware = 'false'

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_mock_hardware:=', use_mock_hardware]),
        value_type=str
    )

    # 0. SAFETY GATE: the only node allowed to publish /servo_node/delta_twist_cmds and
    # /helene_velocity_controller/commands. Producers (teleop, spacemouse, joystick, insertion,
    # MoveIt Servo output) write to /helene/cmd_twist_raw and /helene/cmd_joint_raw. It starts
    # LOCKED, publishes zeros, and is armed with `ros2 service call /safety_gate/rearm
    # std_srvs/srv/Trigger` once /helene/force_monitor/ok has been OK for 2 s.
    # The force sensor monitor (F4) is NOT implemented yet: until it publishes the heartbeat the
    # gate stays locked and the robot cannot be moved through the velocity path (fail-safe).
    safety_gate_node = Node(
        package='controller_helene',
        executable='safety_gate_node',
        name='safety_gate',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            # who may publish the final topics; the third one is written by the hardware interface
            # (inside ros2_control_node) and must have no other publisher (the Python bridge is gone)
            'guard_topics': ['/servo_node/delta_twist_cmds', '/helene_velocity_controller/commands',
                             '/helene_trajectory_controller/joint_commands'],
            'guard_allowed': ['safety_gate', 'safety_gate', 'helene_hw_internal_node'],
        }]
    )
    # UNSAFE test aid: heartbeat that checks nothing. Off by default. Never use it to work with
    # the real arm: it arms the gate without any check of the force sensor.
    mock_monitor_node = Node(
        package='controller_helene',
        executable='mock_safety_monitor',
        name='mock_safety_monitor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('mock_monitor'))
    )

    # 1. Controller Manager Hardware
    controller_manager_yaml = os.path.join(pkg_controller_helene, 'config', 'helene_controllers.yaml')
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{'robot_description': robot_description}, controller_manager_yaml],
        output="screen",
    )

    # 2. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}, sim_time_param]
    )

    # --- MoveIt 2 Configuration ---
    kinematics_yaml = load_yaml('helene_moveit_config', 'config/kinematics.yaml')
    joint_limits_yaml = load_yaml('helene_moveit_config', 'config/joint_limits.yaml')
    ompl_yaml = load_yaml('helene_moveit_config', 'config/ompl_planning.yaml')
    servo_yaml = load_yaml('controller_helene', 'config/servo_params.yaml')

    servo_params_flat = {}
    if servo_yaml:
        if 'servo_node' in servo_yaml and 'ros__parameters' in servo_yaml['servo_node']:
            servo_params_flat = servo_yaml['servo_node']['ros__parameters']
        elif 'moveit_servo' in servo_yaml and 'ros__parameters' in servo_yaml['moveit_servo']:
            servo_params_flat = servo_yaml['moveit_servo']['ros__parameters']
        elif 'ros__parameters' in servo_yaml:
            servo_params_flat = servo_yaml['ros__parameters']
        else:
            servo_params_flat = servo_yaml

    servo_params_final = {}
    if isinstance(servo_params_flat, dict):
        for k, v in servo_params_flat.items():
            servo_params_final[k] = v
            servo_params_final[f'moveit_servo.{k}'] = v

    servo_forced_params = {
        'move_group_name': 'helene_arm',
        'planning_frame': 'base_link',
        'ee_frame_name': 'axis_6',
        'robot_link_command_frame': 'base_link',
        'check_collisions': False,
        'moveit_servo.move_group_name': 'helene_arm',
        'moveit_servo.planning_frame': 'base_link',
        'moveit_servo.ee_frame_name': 'axis_6',
        'moveit_servo.robot_link_command_frame': 'base_link',
        'moveit_servo.check_collisions': False,
    }
    servo_params_final.update(servo_forced_params)
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml if kinematics_yaml else {}}

    planning_pipelines_config = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                                'default_planner_request_adapters/FixWorkspaceBounds '
                                'default_planner_request_adapters/FixStartStateBounds '
                                'default_planner_request_adapters/FixStartStateCollision '
                                'default_planner_request_adapters/FixStartStatePathConstraints',
            'start_state_max_bounds_error': 0.1,
            'planner_configs': ['RRTConnectkConfigDefault'],
            'RRTConnectkConfigDefault': { 'type': 'geometric::RRTConnect', 'range': 0.0 }
        }
    }

    moveit_controllers_config = {
        'moveit_manage_controllers': True,
        'moveit_controller_manager': 'moveit_ros_control_interface/MoveItControllerManager',
        'moveit_ros_control_interface': {
            'ros_control_namespace': '/',
            'ros_control_node_name': 'controller_manager',
            'controller_names': ['helene_trajectory_controller', 'helene_velocity_controller'],
            'helene_trajectory_controller': {
                'type': 'FollowJointTrajectory',
                'action_ns': 'follow_joint_trajectory',
                'default': True,
                'joints': ['q1', 'q2', 'q3', 'q4', 'q5', 'q6'],
            },
            'helene_velocity_controller': {
                'type': 'JointGroupVelocityController',
                'default': False,
                'joints': ['q1', 'q2', 'q3', 'q4', 'q5', 'q6'],
            }
        }
    }

    planning_scene_monitor_config = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    # 3. MoveGroup Node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic_config},
            robot_description_kinematics,
            joint_limits_yaml if joint_limits_yaml else {},
            ompl_yaml if ompl_yaml else {},
            planning_pipelines_config,
            moveit_controllers_config,
            planning_scene_monitor_config,
            sim_time_param,
            {'trajectory_execution.execution_duration_monitoring': False}
        ],
    )

    # 4. RViz2 Node
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic_config},
            robot_description_kinematics,
            joint_limits_yaml if joint_limits_yaml else {},
            ompl_yaml if ompl_yaml else {},
            planning_pipelines_config,
            moveit_controllers_config,
            sim_time_param
        ],
        arguments=['-d', os.path.join(pkg_helene_moveit_config, 'config', 'moveit.rviz')],
    )

    # 5. Joint State Broadcaster Spawner
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        parameters=[sim_time_param]
    )

    # 6. Event Handler: Activate velocity controller for MoveIt Servo upon broadcaster exit
    load_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["helene_velocity_controller"],
                    parameters=[sim_time_param]
                ),
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=["helene_trajectory_controller", "--inactive"],
                    parameters=[sim_time_param]
                )
            ],
        )
    )

    # 7. MoveIt Servo Main Node
    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_node',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic_config},
            robot_description_kinematics,
            joint_limits_yaml if joint_limits_yaml else {},
            servo_params_final,
            sim_time_param
        ],
    )

    # 8. Force Sensor Bridge: Vector3 -> WrenchStamped (axis_6)
    raw_meas_to_wrench_node = Node(
        package='controller_helene',
        executable='raw_meas_to_wrench',
        name='raw_meas_to_wrench',
        output='screen',
        parameters=[
            {'sensor_frame_id': 'axis_6'},
            {'scale_factor': 1000.0},
            sim_time_param
        ]
    )

    # 9. Admittance Teleop Node: WrenchStamped -> Rotation TF -> TwistStamped
    force_servo_teleop_node = Node(
        package='controller_helene',
        executable='helene_force_servo_teleop',
        name='helene_force_servo_teleop',
        output='screen',
        parameters=[
            {'sensor_frame': 'axis_6'},
            {'command_frame': 'base_link'},
            sim_time_param
        ]
    )

    # 10. Micro-ROS Agent Node (serial communication with ESP32)
    microros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=['serial', '--dev', '/dev/helene_esp', '-b', '460800']
    )

    # 11. Automatic Controller Switcher Node for Force Teleoperation
    force_controller_switcher_script = """
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from controller_manager_msgs.srv import SwitchController, ListControllers

class ForceControllerSwitcher(Node):
    def __init__(self):
        super().__init__('force_controller_switcher')
        # listens to the OUTPUT of the safety gate: controllers are switched only for motion it lets through
        self.sub = self.create_subscription(TwistStamped, '/servo_node/delta_twist_cmds', self.cb, 10)

        self.cli_list = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.cli_switch = self.create_client(SwitchController, '/controller_manager/switch_controller')

        self.is_switching = False

    def check_and_switch_controller(self):
        if self.is_switching or not self.cli_list.service_is_ready():
            return

        req = ListControllers.Request()
        future = self.cli_list.call_async(req)
        future.add_done_callback(self._on_list_controllers_done)

    def _on_list_controllers_done(self, future):
        try:
            res = future.result()
            vel_active = False
            traj_active = False

            for ctrl in res.controller:
                if ctrl.name == 'helene_velocity_controller' and ctrl.state == 'active':
                    vel_active = True
                if ctrl.name == 'helene_trajectory_controller' and ctrl.state == 'active':
                    traj_active = True

            if not vel_active and self.cli_switch.service_is_ready():
                self.is_switching = True
                self.get_logger().info('Force teleop activity detected: Switching to helene_velocity_controller...')
                
                switch_req = SwitchController.Request()
                switch_req.activate_controllers = ['helene_velocity_controller']
                if traj_active:
                    switch_req.deactivate_controllers = ['helene_trajectory_controller']
                switch_req.strictness = SwitchController.Request.BEST_EFFORT

                switch_future = self.cli_switch.call_async(switch_req)
                switch_future.add_done_callback(lambda f: setattr(self, 'is_switching', False))
        except Exception as e:
            self.get_logger().error(f"Error during controller switch: {e}")
            self.is_switching = False

    def cb(self, msg):
        moving = any([
            abs(msg.twist.linear.x) > 0.001,
            abs(msg.twist.linear.y) > 0.001,
            abs(msg.twist.linear.z) > 0.001,
            abs(msg.twist.angular.x) > 0.001,
            abs(msg.twist.angular.y) > 0.001,
            abs(msg.twist.angular.z) > 0.001
        ])

        if moving:
            self.check_and_switch_controller()

def main():
    rclpy.init()
    node = ForceControllerSwitcher()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
"""

    force_controller_switcher_node = ExecuteProcess(
        cmd=[sys.executable, '-c', force_controller_switcher_script],
        output='screen'
    )

    # (removed) The Python "esp32_command_bridge" republished /helene_velocity_controller/commands
    # on helene_trajectory_controller/joint_commands, skipping ros2_control and the safety gate.
    # The hardware interface already publishes that topic; it must stay the only publisher.

    # 13. Service Trigger to Start MoveIt Servo
    start_servo_service = ExecuteProcess(
        cmd=['ros2', 'service', 'call', '/servo_node/start_servo', 'std_srvs/srv/Trigger', '{}'],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('mock_monitor', default_value='false'),
        safety_gate_node,
        mock_monitor_node,
        microros_agent_node,
        force_controller_switcher_node,
        
        TimerAction(
            period=2.0,
            actions=[
                ros2_control_node,
                robot_state_publisher,
                move_group_node,
                rviz2_node,
            ]
        ),
        
        TimerAction(
            period=3.0,
            actions=[joint_state_broadcaster]
        ),
        load_controllers,
        
        TimerAction(
            period=8.0, 
            actions=[
                servo_node,
                raw_meas_to_wrench_node,
                force_servo_teleop_node
            ]
        ),

        TimerAction(
            period=10.0,
            actions=[start_servo_service]
        )
    ])