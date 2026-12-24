import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():

    # Command-line arguments
    tutorial_arg = DeclareLaunchArgument(
        "rviz_tutorial", default_value="False", description="Tutorial flag"
    )

    db_arg = DeclareLaunchArgument(
        "db", default_value="False", description="Database flag"
    )

    # Real hardware uses the TCP bridge below, without a mock controller manager.
    moveit_config = (
        MoveItConfigsBuilder("s360eco", package_name="s360eco_moveit")
        .robot_description(
            file_path="config/s360eco.urdf.xacro",
        )
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .robot_description_semantic(file_path="config/s360eco.srdf")
        .trajectory_execution(file_path="config/tcp_moveit_controllers.yaml")
        .joint_limits(file_path="config/joint_limits.yaml") 
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner"]
        )
        .to_moveit_configs()
    )

    # Start the actual move_group node/action server
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            # The real robot bridge below is the sole /execute_trajectory
            # action server. Loading MoveGroup's action with the same name
            # makes RViz receive responses from two servers and abort.
            {
                "disable_capabilities":
                    "move_group/MoveGroupExecuteTrajectoryAction"
            },
        ],
        arguments=["--ros-args", "--log-level", "info"],
    )

    # RViz
    tutorial_mode = LaunchConfiguration("rviz_tutorial")
    rviz_base = os.path.join(
        get_package_share_directory("s360eco_moveit"), "config"
    )
    rviz_full_config = os.path.join(rviz_base, "moveit.rviz")
    rviz_node_tutorial = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(tutorial_mode),
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_full_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
        condition=UnlessCondition(tutorial_mode),
    )

    # The URDF already defines the fixed world -> base_link transform.
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    # Warehouse mongodb server
    db_config = LaunchConfiguration("db")
    mongodb_server_node = Node(
        package="warehouse_ros_mongo",
        executable="mongo_wrapper_ros.py",
        parameters=[
            {"warehouse_port": 33829},
            {"warehouse_host": "localhost"},
            {"warehouse_plugin": "warehouse_ros_mongo::MongoDatabaseConnection"},
        ],
        output="screen",
        condition=IfCondition(db_config),
    )
    
    publish_sequence_node = Node(
        name="publish_sequence",
        package="s360eco_comm",
        executable="publish_sequence_to_controller",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )
    
    subscribe_sequence_node = Node(
        name="subscribe_joint_states",
        package="s360eco_comm",
        executable="subscribe_joint_states_from_controller",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )



    return LaunchDescription(
        [
            tutorial_arg,
            db_arg,
            robot_state_publisher,
            move_group_node,
            rviz_node,
            rviz_node_tutorial,
            mongodb_server_node,
             publish_sequence_node,
            subscribe_sequence_node,
        ]
    )
