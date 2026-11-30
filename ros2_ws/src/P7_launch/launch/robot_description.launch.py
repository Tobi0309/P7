import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from ament_index_python.packages import get_package_share_directory

from P7_launch.ros2top_launch import register_process


def generate_launch_description():
    # Every node below (also in included launch files) follows /clock when
    # use_sim_time is true, otherwise wall time.
    use_sim_time_argument = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use /clock (simulation or rosbag --clock) instead of wall time.',
    )
    set_use_sim_time = SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time'))

    pkg_path = get_package_share_directory(
        "P7_launch"
    )

    urdf_path = os.path.join(
        pkg_path,
        "urdf",
        "holybro_x500v2_drone.urdf"
    )

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    world_to_camera_init = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_to_camera_init_tf",  # fixed name (default is random) for ros2top / GUI
        arguments=[
            "0", "0", "0",
            "0", "0", "2.74889357",
            "world",
            "camera_init"
        ]
    )

    camera_init_to_world_old = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_init_to_world_old_tf",  # fixed name (default is random) for ros2top / GUI
        arguments=[
            "0", "0", "0",
            "0", "0", "3.1415",
            "camera_init",
            "world_old"
        ]
    )

    # camera_init -> body is published dynamically by FAST-LIO; a static
    # identity here gave `body` two parents in the TF tree.

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description}
        ]
    )

    return LaunchDescription([
        use_sim_time_argument,
        set_use_sim_time,
        camera_init_to_world_old,
        world_to_camera_init,
        robot_state_publisher,
        # ros2top: prebuilt nodes, registered by PID from here.
        *register_process(world_to_camera_init, '/world_to_camera_init_tf', 'Static TF world -> camera_init'),
        *register_process(camera_init_to_world_old, '/camera_init_to_world_old_tf',
                          'Static TF camera_init -> world_old'),
        *register_process(robot_state_publisher, '/robot_state_publisher', 'Drone URDF TF'),
    ])
