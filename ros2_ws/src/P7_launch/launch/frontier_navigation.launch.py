from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue

from P7_launch.stack_config import load_stack_config
from P7_launch.ros2top_launch import register_process


def generate_launch_description():
    p7_share = Path(get_package_share_directory('P7_launch'))
    config = load_stack_config()  # config/basic.yaml + config/advanced.yaml

    rviz_config_argument = DeclareLaunchArgument(
        'rviz_config',
        default_value=str(p7_share / 'rviz' / 'drone.rviz'),
        description='Path to the RViz configuration file.',
    )
    use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulated time.',
    )
    shape_splitting_argument = DeclareLaunchArgument(
        'shape_splitting',
        default_value='false',
        description='Also split frontiers by shape: max_elongation_ratio and min_convexity_ratio '
                    '(advanced.yaml). Viewpoint sampling uses the shape either way.',
    )

    with open(p7_share / 'urdf' / 'holybro_x500v2_drone.urdf') as urdf_file:
        robot_description = urdf_file.read()

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        additional_env={
            'LD_PRELOAD': '/usr/lib/x86_64-linux-gnu/liboctomap.so'
        },
        output='screen',
    )

    frontier_segmentation = Node(
        package='frontier_segmentation',
        executable='frontier_segmentation_node',
        name='frontier_segmentation',
        output='log',
        parameters=[
            config.params('frontier_segmentation'),
            {'use_shape_splitting': ParameterValue(LaunchConfiguration('shape_splitting'), value_type=bool)},
        ],
    )

    frontier_viewpoint_optimization = Node(
        package='frontier_viewpoint_optimization',
        executable='frontier_viewpoint_optimization_node',
        name='frontier_viewpoint_optimization',
        output='log',
        # Viewpoints only inside [floor + min_height, floor + max_height] (floor height map).
        parameters=[config.params('frontier_viewpoint_optimization')],
    )

    frontier_viewpoint_selection = Node(
        package='frontier_viewpoint_selection',
        executable='frontier_viewpoint_selection_node',
        name='frontier_viewpoint_selection',
        output='both',
        parameters=[config.params('frontier_viewpoint_selection')],
    )

    return LaunchDescription(
        [
            use_sim_time_argument,
            shape_splitting_argument,
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            rviz_config_argument,
            rviz,
            frontier_segmentation,
            frontier_viewpoint_optimization,
            frontier_viewpoint_selection,
            # ros2top: rviz2 is prebuilt, so it is registered by PID from here.
            *register_process(rviz, '/rviz', 'RViz for frontier exploration'),
        ]
    )
