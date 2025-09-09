from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Start RViz2 automatically with this launch file.",
        )
    )

    # Initialize Arguments
    gui = LaunchConfiguration("gui")

    # Get URDF
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("four_wheeler_bringup"), "urdf", "four_wheeler.urdf.xacro"]
            ),
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    # Get Controller Config
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("four_wheeler_bringup"),
            "config",
            "four_wheeler_controllers.yaml",
        ]
    )

    # Get RViz Config
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("four_wheeler_bringup"), "rviz", "four_wheeler.rviz"]
    )

    # --- Define the Core Nodes ---
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(gui),
    )

    # --- Define the Spawners and the Fix ---
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )
    
    four_wheeler_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["four_wheeler_base_controller", "--controller-manager", "/controller_manager"],
    )

    # THE FIX: This node forwards the private TF topic to the main /tf topic
    odometry_tf_relay_node = Node(
        package="topic_tools",
        executable="relay",
        name="odometry_tf_relay",
        arguments=["/four_wheeler_base_controller/tf_odometry", "/tf"],
        output="screen"
    )

    # --- Launch Sequence ---
    # Delay RViz until the joint_state_broadcaster is running, which is good practice
    delay_rviz_after_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        )
    )

    return LaunchDescription(
        declared_arguments
        + [
            control_node,
            robot_state_publisher_node,
            joint_state_broadcaster_spawner,
            four_wheeler_controller_spawner,
            odometry_tf_relay_node, # The fix
            delay_rviz_after_broadcaster, # The optional RViz delay
        ]
    )