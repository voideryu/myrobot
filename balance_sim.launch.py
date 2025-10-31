"""
Launch file to bring up Gazebo Sim, spawn the robot with controllers and run a simple balance controller.

This launch file does the following:
  1. Starts Gazebo with an empty world.
  2. Uses the ros_gz_sim spawner to spawn the robot from its URDF at a specified pose.
  3. Runs robot_state_publisher.
  4. Loads and starts the joint_state_broadcaster and the forward effort controller.
  5. Starts the Python balance controller node.

To run:
  ros2 launch g1 balance_sim.launch.py urdf:=<path/to/your/urdf> z:=0.6
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    # Declare arguments for the URDF path and spawn pose.
    urdf_arg = DeclareLaunchArgument(
        "urdf",
        default_value=os.path.join("/mnt/data", "g1_23dof.urdf"),
        description="Absolute path to the robot URDF file.",
    )

    x_arg = DeclareLaunchArgument(
        "x", default_value="0.0", description="Spawn position x coordinate."
    )
    y_arg = DeclareLaunchArgument(
        "y", default_value="0.0", description="Spawn position y coordinate."
    )
    z_arg = DeclareLaunchArgument(
        "z", default_value="0.6", description="Spawn position z coordinate."
    )
    yaw_arg = DeclareLaunchArgument(
        "yaw", default_value="0.0", description="Spawn orientation yaw angle (rad)."
    )

    # Robot description parameter (in case the URDF needs xacro processing).
    # Construct the robot description using xacro. A trailing space is added
    # after "xacro" so that the path to the URDF is separated correctly from the command.
    # Without this space, the command becomes "xacro/home/...", which raises a
    # file-not-found error. See the ROS answers thread for details【893417447368334†L533-L540】.
    robot_description = Command([
        "xacro ",  # include a trailing space to separate the command from the path
        LaunchConfiguration("urdf"),
    ])
    
    # Launch Gazebo Sim server and GUI with the empty world (includes ground plane).
    # This is more reliable than using a custom world file.
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": "-r empty.sdf",  # -r flag starts simulation paused
        }.items(),
    )

    # Spawn the entity directly from a file on disk. The ros_gz_sim "create" executable
    # supports spawning a URDF or SDF using the -file argument【8963199690902†L88-L103】.
    # We remove the -topic argument and do not set a robot_description parameter for
    # the spawner. The robot_description parameter is still set on the
    # robot_state_publisher below.
    spawner = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_entity",
        output="screen",
        arguments=[
            "-file", LaunchConfiguration("urdf"),
            "-name", "g1",
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", LaunchConfiguration("z"),
            "-Y", LaunchConfiguration("yaw"),
        ],
    )

    # Start robot_state_publisher with the same robot description.
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
    )

    # Load controllers via controller_manager spawner nodes.  We explicitly pass
    # the controllers.yaml file using the -p option so that each controller
    # receives its configuration parameters (including the `joints` list) even
    # when the controller manager has already loaded the parameter file.  See
    # https://control.ros.org/rolling/doc/ros2_control/controller_manager/doc/userdoc.html
    # for details on spawner arguments【194338051514436†L739-L761】.
    controllers_param = os.path.join(
        get_package_share_directory("g1"), "config", "controllers.yaml"
    )
    load_js = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "-p",
            controllers_param,
        ],
        output="screen",
    )
    load_eff = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "effort_group",
            "--controller-manager",
            "/controller_manager",
            "-p",
            controllers_param,
        ],
        output="screen",
    )

    # Bridge the `/clock` topic from Gazebo to ROS.  When use_sim_time is true,
    # the controller manager and other nodes require a valid clock to operate.
    # This node publishes the simulation clock on the /clock topic.
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen",
    )

    # Balance controller node.
    balance_ctrl = Node(
        package="g1",
        executable="balance_controller",
        output="screen",
        parameters=[
            {
                "kp_hip": 80.0,
                "kd_hip": 4.0,
                "kp_ank": 120.0,
                "kd_ank": 6.0,
                "target_pitch_deg": 0.0,
            }
        ],
    )

    return LaunchDescription(
        [
            urdf_arg,
            x_arg,
            y_arg,
            z_arg,
            yaw_arg,
            gz,
            rsp,
            spawner,
            load_js,
            load_eff,
            clock_bridge,
            balance_ctrl,
        ]
    )
