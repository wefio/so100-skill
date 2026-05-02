"""
SO100 Visualization Launch File

Shows SO100 robot model in RViz with correct joint positions.
URDF uses package://so100/meshes/ paths — so100 must be built with colcon first.

Usage:
    colcon build --packages-select so100 so100_moveit_config
    source ~/lerobot/install/setup.bash
    ros2 launch so100_moveit_config demo.launch.py
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    # Absolute path to URDF — mesh paths are package://so100/meshes/...
    urdf_path = '/home/ros/lerobot/src/lerobot/skill/ros/so100/so100.urdf'
    srdf_path = '/home/ros/lerobot/src/lerobot/skill/ros/so100_moveit_config/config/so100.srdf'

    with open(urdf_path, 'r') as f:
        urdf_content = f.read()
    with open(srdf_path, 'r') as f:
        srdf_content = f.read()

    # robot_state_publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': urdf_content}],
        output='screen',
    )

    # Joint state publisher — publishes /joint_states from URDF joints
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
    )

    # Static TF (world to base link)
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_base_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base'],
        output='screen',
    )

    # RViz
    rviz_config = '/home/ros/lerobot/src/lerobot/skill/ros/so100_moveit_config/launch/so100.rviz'
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'robot_description': urdf_content}],
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher,
        static_tf,
        rviz,
    ])
