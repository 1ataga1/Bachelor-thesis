import os
import yaml
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

def load_yaml(package_name, relative_path):
    pkg_share = get_package_share_directory(package_name)
    yaml_path = os.path.join(pkg_share, relative_path)
    try:
        with open(yaml_path, 'r') as file:
            return yaml.safe_load(file)
    except FileNotFoundError:
        print(f"Warning: Could not find {yaml_path}")
        return {}

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("dual_robot_system", package_name="tesi_fin").to_moveit_configs()
    # Load parameters
    kinematics = load_yaml("tesi_fin", "config/kinematics.yaml")
    joint_limits_config = load_yaml("tesi_fin", "config/joint_limits.yaml")
    planning = joint_limits_config.get("joint_limits", {}) if joint_limits_config else {}
    
    # Create MoveIt demo launch
    moveit_launch = generate_demo_launch(moveit_config)
    
    # Parameters for nodes
    node_parameters = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        moveit_config.planning_pipelines,
        moveit_config.trajectory_execution,
        moveit_config.planning_scene_monitor,
        moveit_config.sensors_3d,
        kinematics,
        {"planning": planning}
    ]
    
    # Create the composable node container per il TUO nodo
    container = ComposableNodeContainer(
        name='pick_and_place_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='tesi_fin',
                plugin='DualRobotPickAndPlaceNode',
                name='dual_robot_pick_and_place_node',
                parameters=node_parameters + [
                    {"execute": True},
                    {"use_sim_time": False}
                ]
            )
        ],
        output='screen'
    )
    
    
    return LaunchDescription([
        moveit_launch,
        TimerAction( period=8.0, actions=[container])
    ])
