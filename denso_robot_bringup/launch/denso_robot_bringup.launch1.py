# Copyright (c) 2021 DENSO WAVE INCORPORATED
# Modified: add explicit robot_description_planning injection for MoveIt2
# License: Apache-2.0

import os
import yaml
from typing import Iterable, Text
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_context import LaunchContext
from launch.substitution import Substitution
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

# ---------- helpers ----------
def load_yaml(package_name, file_path):
    pkg = get_package_share_directory(package_name)
    abs_path = os.path.join(pkg, file_path)
    with open(abs_path, 'r') as f:
        return yaml.safe_load(f)

class TextJoinSubstitution(Substitution):
    def __init__(self, substitutions: Iterable, text: Text, sequence: Text) -> None:
        super().__init__()
        from launch.utilities import normalize_to_list_of_substitutions
        self.__subs = normalize_to_list_of_substitutions(substitutions)
        self.__text = text
        self.__seq = sequence
    @property
    def substitutions(self) -> Iterable[Substitution]:
        return self.__subs
    def describe(self) -> Text:
        return "LocalVar('{}')".format(' + '.join([s.describe() for s in self.__subs]))
    def perform(self, context: LaunchContext) -> Text:
        done = [s.perform(context) for s in self.__subs]
        return self.__seq.join(done) + self.__seq + self.__text

# ---------- main ----------
def generate_launch_description():
    # ---- Declare args (与原文件一致) ----
    args = []
    args += [DeclareLaunchArgument('model', description='DENSO robot model/series.')]
    args += [DeclareLaunchArgument('send_format', default_value='288')]
    args += [DeclareLaunchArgument('recv_format', default_value='292')]
    args += [DeclareLaunchArgument('bcap_slave_control_cycle_msec', default_value='8.0')]
    args += [DeclareLaunchArgument('ip_address', default_value='192.168.0.1')]
    args += [DeclareLaunchArgument('description_package', default_value='denso_robot_descriptions')]
    args += [DeclareLaunchArgument('description_file', default_value='denso_robot.urdf.xacro')]
    args += [DeclareLaunchArgument('moveit_config_package', default_value='denso_robot_moveit_config')]
    args += [DeclareLaunchArgument('moveit_config_file', default_value='denso_robot.srdf.xacro')]
    args += [DeclareLaunchArgument('namespace', default_value='')]
    args += [DeclareLaunchArgument('controllers_file', default_value='denso_robot_controllers.yaml')]
    args += [DeclareLaunchArgument('robot_controller', default_value='denso_joint_trajectory_controller')]
    args += [DeclareLaunchArgument('sim', default_value='true')]
    args += [DeclareLaunchArgument('verbose', default_value='false')]

    # ---- LaunchConfigurations ----
    model = LaunchConfiguration('model')
    ip_address = LaunchConfiguration('ip_address')
    send_format = LaunchConfiguration('send_format')
    recv_format = LaunchConfiguration('recv_format')
    bcap_cycle = LaunchConfiguration('bcap_slave_control_cycle_msec')
    description_package = LaunchConfiguration('description_package')
    description_file = LaunchConfiguration('description_file')
    moveit_config_package = LaunchConfiguration('moveit_config_package')
    moveit_config_file = LaunchConfiguration('moveit_config_file')
    namespace = LaunchConfiguration('namespace')
    sim = LaunchConfiguration('sim')
    verbose = LaunchConfiguration('verbose')
    controllers_file = LaunchConfiguration('controllers_file')
    robot_controller = LaunchConfiguration('robot_controller')

    denso_robot_core_pkg = get_package_share_directory('denso_robot_core')
    denso_robot_control_parameters = {
        'denso_bcap_slave_control_cycle_msec': bcap_cycle,
        'denso_config_file': PathJoinSubstitution([denso_robot_core_pkg, 'config', 'config.xml'])
    }

    # ---- Robot Description (URDF/Xacro) ----
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare(description_package), 'urdf', description_file]),
        ' ',
        'ip_address:=', ip_address, ' ',
        'model:=', model, ' ',
        'send_format:=', send_format, ' ',
        'recv_format:=', recv_format, ' ',
        'namespace:=', namespace, ' ',
        'verbose:=', verbose, ' ',
        'sim:=', sim, ' ',
    ])
    robot_description = {'robot_description': robot_description_content}

    # ---- SRDF / kinematics ----
    robot_description_semantic_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare(moveit_config_package), 'srdf', moveit_config_file]),
        ' ',
        'model:=', model, ' ',
        'namespace:=', namespace, ' ',
    ])
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}
    kinematics_yaml = load_yaml('denso_robot_moveit_config', 'config/kinematics.yaml')
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # ---- OMPL planning ----
    ompl_planning_pipeline_config = {'move_group': {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': ' '.join([
            'default_planner_request_adapters/AddTimeOptimalParameterization',
            'default_planner_request_adapters/FixWorkspaceBounds',
            'default_planner_request_adapters/FixStartStateBounds',
            'default_planner_request_adapters/FixStartStateCollision',
            'default_planner_request_adapters/FixStartStatePathConstraints',
        ]),
        'start_state_max_bounds_error': 0.1,
    }}
    ompl_planning_yaml = load_yaml('denso_robot_moveit_config', 'config/ompl_planning.yaml')
    ompl_planning_pipeline_config['move_group'].update(ompl_planning_yaml)

    # ---- Controllers & execution ----
    moveit_controllers = {
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    }
    moveit_controllers_file = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), 'robots', model, 'config/moveit_controllers.yaml']
    )
    trajectory_execution = {
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'planning_scene_monitor_options': {
            'name': 'planning_scene_monitor',
            'robot_description': 'robot_description',
            'joint_state_topic': '/joint_states',
            'attached_collision_object_topic': '/move_group/planning_scene_monitor',
            'publish_planning_scene_topic': '/move_group/publish_planning_scene',
            'monitored_planning_scene_topic': '/move_group/monitored_planning_scene',
            'wait_for_initial_state_timeout': 10.0,
        },
    }
    occupancy_map_monitor_parameters = {
        'sensors': ['3D_sensor'],
        '3D_sensor': {'sensor_plugin': ''},
    }

    # ---- ros2_control（真机时启用）----
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), 'robots', model, 'config', controllers_file]
    )
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        condition=UnlessCondition(sim),
        parameters=[robot_description, robot_controllers, denso_robot_control_parameters],
        output={'stdout': 'screen', 'stderr': 'screen'},
    )

    # ---- robot_state_publisher ----
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[{'use_sim_time': sim}, robot_description],
    )

    # ---- controller spawners ----
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['denso_joint_state_broadcaster', '--controller-manager', '/controller_manager']
    )
    robot_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[LaunchConfiguration('robot_controller'), '-c', '/controller_manager']
    )

    # ---- RViz ----
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), 'rviz', 'view_robot.rviz']
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_moveit',
        output='log',
        arguments=['-d', rviz_config_file],
        parameters=[robot_description, robot_description_semantic, ompl_planning_pipeline_config, robot_description_kinematics],
    )

    # ---- static TF ----
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        output='log',
        arguments=['--frame-id', 'world', '--child-frame-id', TextJoinSubstitution([namespace], 'base_link', '')]
    )

    # ---- Gazebo (sim:=true) ----
    gazebo = ExecuteProcess(
        condition=IfCondition(sim),
        cmd=['gazebo', '--verbose', 'worlds/empty.world', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        condition=IfCondition(sim),
        arguments=['-topic', 'robot_description', '-entity', model],
        output='screen'
    )

    # ---- 关键：以 OpaqueFunction 方式创建 move_group，注入 robot_description_planning ----
    def _spawn_move_group(context: LaunchContext):
        mdl = model.perform(context)  # 解析 LaunchConfiguration
        jl_path = os.path.join(
            get_package_share_directory('denso_robot_moveit_config'),
            'robots', mdl, 'config', 'joint_limits.yaml'
        )
        data = {}
        if os.path.exists(jl_path):
            with open(jl_path, 'r') as f:
                data = yaml.safe_load(f) or {}

        # 兼容 /**:、/move_group:、move_group: 三种头
        heads = ['/**', '/move_group', 'move_group']
        rdp = {}
        defaults = {}
        for h in heads:
            section = (data.get(h) or {}).get('ros__parameters', {}) if data.get(h) else {}
            if not rdp and 'robot_description_planning' in section:
                rdp = section['robot_description_planning']
            for k in ('default_velocity_scaling_factor', 'default_acceleration_scaling_factor'):
                if k in section and k not in defaults:
                    defaults[k] = section[k]

        # 如果还没取到，允许使用简化文件（纯字典版）
        if not rdp and 'robot_description_planning' in data:
            rdp = data['robot_description_planning']
        for k in ('default_velocity_scaling_factor', 'default_acceleration_scaling_factor'):
            if k in data and k not in defaults:
                defaults[k] = data[k]

        params = [
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            {'robot_description_planning': rdp},   # <<<< 直接注入
            defaults,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            moveit_controllers_file,
            occupancy_map_monitor_parameters,
            planning_scene_monitor_parameters,
            {'use_sim_time': sim},
        ]
        return [Node(package='moveit_ros_move_group', executable='move_group',
                     output='screen', parameters=params)]

    move_group_node = OpaqueFunction(function=_spawn_move_group)

    nodes = [
        control_node,
        robot_controller_spawner,
        move_group_node,
        rviz_node,
        static_tf,
        gazebo,
        spawn_entity,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
    ]

    return LaunchDescription(args + nodes)
