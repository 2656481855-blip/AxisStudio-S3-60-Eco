import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # 获取包目录路径
    s360eco_description_dir = get_package_share_directory('s360eco_description')
    
    # 定义URDF和RViz配置文件路径
    default_urdf_path = os.path.join(s360eco_description_dir, 'urdf', 'xacro', 's360eco.xacro')
    default_rviz_config = os.path.join(s360eco_description_dir, 'rviz', 'display.rviz')
    # Some source copies do not contain a saved RViz layout.
    rviz_arguments = ['-d', default_rviz_config] if os.path.isfile(default_rviz_config) else []

    # 声明启动参数
    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=default_urdf_path,
        description='Path to robot urdf file'
    )

    # 创建机器人描述参数
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str
    )

    # 机器人状态发布节点
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            # 'use_sim_time': False  # 根据需求调整
        }]
    )


    # 关节状态发布节点
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )

    # RViz2节点
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=rviz_arguments,
        output='screen'
    )

    return LaunchDescription([
        model_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz2_node
    ])
