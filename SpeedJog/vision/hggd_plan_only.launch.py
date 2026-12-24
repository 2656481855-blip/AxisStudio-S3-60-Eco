"""Local MoveIt planning only: no controller, comm bridge, or execution capability."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import yaml


def generate_launch_description():
    reference = Path(__file__).resolve().parents[2] / "Heatmap-grasp-reference"
    description = reference / "src/s360eco_description"
    config_dir = reference / "src/s360eco_moveit/config"
    # Read the pinned model/config/meshes, independent of an older installed
    # s360eco package. The source checkout remains untouched.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from vendor_collision_model import model_description
    urdf, semantic, controller_model = model_description()
    ompl = yaml.safe_load((config_dir/"ompl_planning.yaml").read_text())
    # Humble's adapter/plugin key names changed in Jazzy. Use the installed
    # Jazzy adapter chain, retaining the reference planner and planner settings.
    defaults = Path(get_package_share_directory("moveit_configs_utils"))/"default_configs/ompl_planning.yaml"
    jazzy = yaml.safe_load(defaults.read_text())
    ompl.pop("planning_plugin", None)
    for key in ("planning_plugins", "request_adapters", "response_adapters"):
        ompl[key] = jazzy[key]
    limits = yaml.safe_load((config_dir/"joint_limits.yaml").read_text())
    # Humble TOTG used 1 rad/s² when the source left acceleration unbounded:
    # moveit/moveit2(humble), time_optimal_trajectory_generation.cpp:962-979.
    # Jazzy instead refuses to time the path. Make that documented legacy
    # fallback explicit, retaining the request's original .10 scaling. The
    # controller adapter applies its own actual speed/acceleration capability.
    for name in ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"):
        bound = limits["joint_limits"][name]
        index = int(name[-1])-1
        position_limit = float(controller_model.limits[index])-.003-1e-9
        bound.update(has_position_limits=True, min_position=-position_limit, max_position=position_limit)
        if not bound.get("has_acceleration_limits", False):
            bound["has_acceleration_limits"], bound["max_acceleration"] = True, 1.0
    config = {
        "robot_description": urdf,
        "robot_description_semantic": semantic,
        "robot_description_kinematics": yaml.safe_load((config_dir/"kinematics.yaml").read_text()),
        "robot_description_planning": limits,
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "publish_robot_description": True,
        "publish_robot_description_semantic": True,
    }
    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", "52"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="hggd_plan_robot_state_publisher", output="log",
             parameters=[{"robot_description": urdf}]),
        Node(package="moveit_ros_move_group", executable="move_group", name="move_group",
             output="log", parameters=[config, {
                 "allow_trajectory_execution": False,
                 "moveit_manage_controllers": False,
                 "disable_capabilities": "move_group/MoveGroupExecuteTrajectoryAction",
             }]),
    ])
