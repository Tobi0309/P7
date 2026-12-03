import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

from P7_launch.stack_config import load_stack_config


def include(package, launch_file, **kwargs):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', launch_file)
        ),
        **kwargs,
    )


def generate_launch_description():
    # Every node below (also in included launch files) follows /clock when
    # use_sim_time is true, otherwise wall time.
    use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use /clock (simulation or rosbag --clock) instead of wall time.',
    )
    human_detection_argument = DeclareLaunchArgument(
        'human_detection',
        default_value='true',
        description='Run YOLO human detection (finishes exploration after min_detections consecutive hits).',
    )
    shape_splitting_argument = DeclareLaunchArgument(
        'shape_splitting',
        default_value='false',
        description='Also split frontiers by elongation and convexity (limits in advanced.yaml).',
    )
    set_use_sim_time = SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time'))

    # Tuning parameters of the planning nodes: config/basic.yaml + config/advanced.yaml.
    config = load_stack_config()

    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}.items()
    mapping = include('P7_launch', 'mapping.launch.py', launch_arguments=sim_time)

    # ego-planner (local planner) and its trajectory server, drone 0. Same nodes and remappings as
    # ego_planner's advanced_param_live.launch.py, with the parameters from the config files.
    # Its local map rolls in x, y and z with the drone (no height limits of its own).
    ego_planner = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='drone_0_ego_planner_node',
        output='screen',
        remappings=[
            ('odom_world', '/Odometry_base_link'),
            ('planning/bspline', 'drone_0_planning/bspline'),
            ('planning/data_display', 'drone_0_planning/data_display'),
            ('planning/broadcast_bspline_from_planner', '/broadcast_bspline'),
            ('planning/broadcast_bspline_to_planner', '/broadcast_bspline'),
            ('goal_point', 'drone_0_plan_vis/goal_point'),
            ('global_list', 'drone_0_plan_vis/global_list'),
            ('init_list', 'drone_0_plan_vis/init_list'),
            ('optimal_list', 'drone_0_plan_vis/optimal_list'),
            ('a_star_list', 'drone_0_plan_vis/a_star_list'),
            ('grid_map/odom', '/Odometry_imu'),
            ('grid_map/cloud', '/cloud_registered'),
            ('grid_map/pose', 'drone_0_camera_pose'),
            ('grid_map/depth', 'drone_0_depth_image'),
            ('grid_map/occupancy_inflate', 'drone_0_grid/grid_map/occupancy_inflate'),
        ],
        parameters=[config.params('ego_planner')],
    )
    traj_server = Node(
        package='ego_planner',
        executable='traj_server',
        name='drone_0_traj_server',
        output='screen',
        remappings=[
            ('position_cmd', 'drone_0_planning/pos_cmd'),
            ('planning/bspline', 'drone_0_planning/bspline'),
        ],
        parameters=[config.params('traj_server')],
    )

    # DSP (global planner) on the camera-FOV filtered OctoMap; keeps its path inside
    # [floor + min_height, floor + max_height] (floor height map).
    dsp = Node(
        package='dsp',
        executable='dsp',
        name='dsp',
        output='screen',
        parameters=[config.params('dsp')],
    )
    px4_controller = include('P7_px4_fastlio_bridge', 'px4_fastlio_bridge.launch.py', launch_arguments=sim_time)
    # Frontier exploration: segmentation, viewpoint optimization, viewpoint selection (and its RViz).
    # Selection idles until: ros2 service call /frontier_viewpoint_selection/start std_srvs/srv/Trigger
    frontier_navigation = include(
        'P7_launch', 'frontier_navigation.launch.py',
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'shape_splitting': LaunchConfiguration('shape_splitting'),
        }.items(),
    )

    # 2D floor height map (/floor_height_map) from DSP's OctoMap, with DSP's floor method.
    floor_height_map = Node(
        package='P7_topdown_map',
        executable='floor_height_map_node',
        name='floor_height_map',
        output='screen',
        parameters=[config.params('floor_height_map')],
    )

    pos_cmd_to_px4 = Node(
        package='P7_control_io_handler',
        executable='pos_cmd_to_px4',
        name='pos_cmd_to_px4',
        output='screen',
        parameters=[{
            'position_command_topic': '/drone_0_planning/pos_cmd',
            'px4_odometry_topic': '/fmu/out/vehicle_odometry',
        }],
    )

    # Goal on /goal -> DSP (dsp/set_goal service) at the average flight height
    goal_converter_dsp = Node(
        package='P7_helper',
        executable='goal_converter_dsp',
        name='goal_converter_dsp',
        output='screen',
        parameters=[config.goal_converter_params()],
    )
    
    # YOLO human detection on the RGB camera. After min_detections consecutive frames with a person
    # it calls /frontier_viewpoint_selection/finish, which ends the exploration.
    yolo_human_detection = Node(
        package='P7_human_detection',
        executable='yolo_human_detection',
        name='yolo_human_detection',
        output='screen',
        parameters=[config.params('human_detection')],
        condition=IfCondition(LaunchConfiguration('human_detection')),
    )

    return LaunchDescription([
        use_sim_time_argument,
        human_detection_argument,
        shape_splitting_argument,
        set_use_sim_time,
        mapping,
        floor_height_map,
        ego_planner,
        traj_server,
        dsp,
        goal_converter_dsp,
        pos_cmd_to_px4,
        px4_controller,
        frontier_navigation,
        yolo_human_detection,
    ])
