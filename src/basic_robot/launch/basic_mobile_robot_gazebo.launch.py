import os
import math
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Set the path to this package
    pkg_share = FindPackageShare(package="basic_robot").find(
        "basic_robot"
    )

    # Set default model and RVIZ config
    default_model_path = os.path.join(pkg_share, "models/wildthumper/model.sdf")
    default_rviz_config_path = os.path.join(pkg_share, "rviz/wildthumper_config.rviz")

    # Set the path to the Gazebo ROS package
    pkg_ros_gz_sim = FindPackageShare(package="ros_gz_sim").find("ros_gz_sim")

    # Set the path to the world file
    world_file_name = "smalltown.sdf"
    world_path = os.path.join(
        pkg_share, "worlds", world_file_name
    )

    # Set the path to the SDF model files.
    pkg_models_path = os.path.join(pkg_share, "models")
    os.environ["GZ_SIM_RESOURCE_PATH"] += os.pathsep + pkg_models_path
    os.environ["GZ_SIM_RESOURCE_PATH"] += os.pathsep + os.path.join(pkg_share, "..")

    # Launch configuration variables specific to simulation
    model = LaunchConfiguration("model")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Declare the launch arguments
    declare_model_path_cmd = DeclareLaunchArgument(
        name="model",
        default_value=default_model_path,
        description="Absolute path to robot urdf file",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        name="rviz_config_file",
        default_value=default_rviz_config_path,
        description="Full path to the RVIZ config file to use",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        name="use_robot_state_pub",
        default_value="True",
        description="Whether to start the robot state publisher",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        name="use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="True",
        description="Use simulation (Gazebo) clock if true",
    )

    # Specify the actions

    # Subscribe to the joint states of the robot, and publish the 3D pose of each link
    start_robot_state_publisher_cmd = Node(
        condition=IfCondition(use_robot_state_pub),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "robot_description": ParameterValue(Command([
                    # Workaround to correctly parse meshes in RViz
                    "sed 's|model://wildthumper|package://basic_robot/models/wildthumper|g' ",
                    model
                ]), value_type=str),
            }
        ],
    )

    # Launch RViz
    start_rviz_cmd = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
    )

    # Gazebo
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": "-v 4 -r " + world_path}.items(),
        # launch_arguments={"gz_args": "-v 4 " + world_path}.items(),
    )

    spawn_robot_node = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-entity", "wildthumper",
            "-x", "1.6",
            "-z", "0.35",
            "-Y", "{}".format(math.pi)
        ],
        output="screen",
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
        ],
        output="screen",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_model_path_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_sim_time_cmd)

    # Add any actions
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_rviz_cmd)
    ld.add_action(gazebo_launch)
    ld.add_action(spawn_robot_node)
    ld.add_action(bridge_node)

    return ld
