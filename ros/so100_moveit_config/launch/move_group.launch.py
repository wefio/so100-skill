"""
SO100 MoveGroup Launch — Conforms to moveit_resources_panda_moveit_config standard layout.

Uses moveit_configs_utils for standard MoveIt2 configuration.
The URDF is loaded from the so100 package (so100/so100.urdf).

Usage:
    colcon build --packages-select so100 so100_moveit_config
    source ~/lerobot/install/setup.bash
    ros2 launch so100_moveit_config move_group.launch.py
"""

import os
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def load_yaml(file_path):
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    # Package paths
    so100_pkg = get_package_share_directory('so100')
    config_pkg = get_package_share_directory('so100_moveit_config')

    # Load URDF from so100 package (installed by so100/setup.py)
    urdf_path = os.path.join(so100_pkg, 'so100.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # Build MoveIt config via moveit_configs_utils
    moveit_config = (
        MoveItConfigsBuilder("so100_moveit_config", package_name="so100_moveit_config")
        .robot_description_semantic(file_path="config/so100.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # Build full parameters dict (merge URDF with moveit_configs utils output)
    kinematics_config = load_yaml(os.path.join(config_pkg, 'config', 'kinematics.yaml'))
    joint_limits_config = load_yaml(os.path.join(config_pkg, 'config', 'joint_limits.yaml'))
    ompl_config = load_yaml(os.path.join(config_pkg, 'config', 'ompl_planning.yaml'))

    params = {
        'robot_description': robot_description,
        **moveit_config.to_dict(),
        'robot_description_kinematics': kinematics_config,
    }

    # Override joint_limits with our config (merge)
    if 'robot_description_planning' not in params:
        params['robot_description_planning'] = {}
    params['robot_description_planning'].update({
        'joint_limits': joint_limits_config.get('joint_limits', {})
    })

    # Package root — ament_python installs entry_points to bin/, not libexec/
    # get_package_share_directory returns install/so100/share/so100
    so100_pkg_root = os.path.dirname(os.path.dirname(get_package_share_directory('so100')))

    # move_group node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[params],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    # SO100 state setter — run after move_group is up so /get_planning_scene is available
    so100_set_state = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[os.path.join(so100_pkg_root, 'bin', 'so100_set_state')],
                output='screen',
            )
        ],
    )

    # Load SRDF directly from file for RViz (moveit_configs_builder may not populate robot_description_semantic)
    srdf_path = os.path.join(config_pkg, 'config', 'so100.srdf')
    with open(srdf_path, 'r') as f:
        robot_description_semantic = f.read()

    # RViz
    rviz_config = os.path.join(config_pkg, 'launch', 'so100_moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'robot_description': robot_description,
            'robot_description_semantic': robot_description_semantic,
            'robot_description_kinematics': kinematics_config,
        }],
    )

    # Static TF: world → base
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_base_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base'],
        output='screen',
    )

    return LaunchDescription([
        move_group_node,
        static_tf,
        rviz_node,
        so100_set_state,
    ])
