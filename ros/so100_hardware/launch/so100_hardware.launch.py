"""
SO100 Hardware/Simulation Launch — unified URDF (visual + collision).

Launches:
  1. ros2_control_node (mock_components in sim, C++ plugin in hw mode)
  2. Joint state broadcaster + arm controller
  3. robot_state_publisher (TF for RViz mesh rendering)
  4. move_group (MoveIt)
  5. RViz

The same merged URDF (so100_sim_visual_urdf.urdf) is the base for both modes.
When use_hardware=true, the hardware plugin is swapped in via configure_urdf(),
giving MoveIt collision geometry even in hardware mode.

Usage:
  # Simulation mode
  ros2 launch so100_hardware so100_hardware.launch.py use_hardware:=false

  # Hardware mode (C++ plugin + bridge)
  ros2 launch so100_hardware so100_hardware.launch.py use_hardware:=true

  # Manual bridge (hardware mode only):
  conda run -n lerobot python3 $(colcon find --prefix install so100_hardware) \
      /lib/so100_hardware/so100_hardware_bridge.py --port /dev/ttyACM1 --id so100_bridge
"""

import json
import os
import signal
import time
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

# ── Instance registry ────────────────────────────────────────────────────
INSTANCE_FILE = '/tmp/so100_launch_instances.json'


def _load_registry():
    try:
        with open(INSTANCE_FILE, 'r') as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return []


def _save_registry(entries):
    with open(INSTANCE_FILE, 'w') as f:
        json.dump(entries, f)


def _kill_process(pid):
    """Kill a process and its group. Returns True if killed."""
    try:
        pgid = os.getpgid(pid)
        os.killpg(pgid, signal.SIGTERM)
        return True
    except (ProcessLookupError, PermissionError, OSError):
        return False


def _is_alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except (ProcessLookupError, PermissionError):
        return False


def _prune_registry():
    """Remove dead entries from registry, return surviving entries."""
    entries = _load_registry()
    alive = [e for e in entries if _is_alive(e.get('pid', 0))]
    _save_registry(alive)
    return alive


def register_instance(kind: str, name: str) -> dict:
    """Register a component instance, kill stale ones with same kind+name.

    Args:
        kind: 'arm' or 'cube'
        name: instance name (e.g. 'so100', 'red_cube')

    Returns:
        dict with: {prior: int, killed: int, total_alive: int, conflicts: list}
    """
    now = time.time()
    this_pid = os.getpid()

    # Prune dead entries
    alive = _prune_registry()

    # Find conflicts: same kind+name, different PID
    conflicts = [e for e in alive
                 if e.get('kind') == kind and e.get('name') == name
                 and e.get('pid') != this_pid]

    killed = 0
    for e in conflicts:
        if _kill_process(e['pid']):
            print(f"[registry] Killed stale {kind} '{name}' PID {e['pid']}")
            killed += 1

    # Wait for cleanup
    if killed:
        time.sleep(1.0)
        alive = [e for e in alive if _is_alive(e.get('pid', 0))]

    # Register this instance
    entry = {
        'kind': kind,
        'name': name,
        'pid': this_pid,
        'pgid': os.getpgid(this_pid),
        'time': now,
    }
    alive.append(entry)
    _save_registry(alive)

    result = {
        'prior': len(conflicts),
        'killed': killed,
        'total_alive': len(alive),
        'conflicts': [e['pid'] for e in conflicts],
    }
    print(f"[registry] {kind}/{name} registered PID {this_pid} — "
          f"conflicts: {result['prior']}, killed: {killed}, "
          f"total alive: {result['total_alive']}")
    return result


def unregister_instance():
    """Remove this instance from registry."""
    this_pid = os.getpid()
    entries = _load_registry()
    entries = [e for e in entries if e.get('pid') != this_pid]
    _save_registry(entries)


def load_yaml(file_path):
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)


def load_file(file_path):
    with open(file_path, 'r') as f:
        return f.read()


def configure_urdf(base_urdf: str, use_hardware: bool) -> str:
    """Replace hardware plugin in URDF based on mode.

    Base URDF uses mock_components/GenericSystem.
    When use_hardware=True, swap to C++ plugin + socket_path param.
    The rest of the URDF (links, joints, collision, inertial) is identical.
    """
    if not use_hardware:
        return base_urdf
    urdf = base_urdf.replace(
        "<plugin>mock_components/GenericSystem</plugin>",
        '<plugin>so100_hardware/SO100HardwareInterface</plugin>\n'
        '      <param name="socket_path">/tmp/so100_hardware.sock</param>'
    )
    urdf = urdf.replace('name="so100_sim"', 'name="so100_hardware"')
    return urdf


def _register_on_launch(context):
    """OpaqueFunction: register arm + cube before launching nodes."""
    import atexit
    atexit.register(unregister_instance)

    cube_name = context.launch_configurations.get('cube_name', 'red_cube')

    arm_result = register_instance('arm', 'so100')
    cube_result = register_instance('cube', cube_name)

    if arm_result['prior'] > 0:
        print(f"[registry] WARNING: replaced {arm_result['prior']} existing arm instance(s)")
    if cube_result['prior'] > 0:
        print(f"[registry] WARNING: replaced {cube_result['prior']} existing cube '{cube_name}' instance(s)")

    return []


def generate_launch_description():
    # Package paths
    config_pkg = get_package_share_directory('so100_moveit_config')
    hardware_pkg = get_package_share_directory('so100_hardware')

    # ── Launch arguments ────────────────────────────────────────────────────────
    use_hardware = LaunchConfiguration('use_hardware', default='false')
    port = LaunchConfiguration('port', default='/dev/ttyACM2')
    cube_name = LaunchConfiguration('cube_name', default='red_cube')

    # ── URDF ─────────────────────────────────────────────────────────────────
    # Load the full URDF (visual+collision+inertial+ros2_control with mock).
    # For hardware mode, configure_urdf swaps the plugin to C++ SO100HardwareInterface.
    sim_urdf = load_file(os.path.join(hardware_pkg, 'config', 'so100_sim_visual_urdf.urdf'))
    hw_urdf = configure_urdf(sim_urdf, True)

    # ── SRDF ─────────────────────────────────────────────────────────────────
    srdf_path = os.path.join(config_pkg, 'config', 'so100.srdf')
    robot_description_semantic = load_file(srdf_path)

    # ── MoveIt config ─────────────────────────────────────────────────────────
    moveit_config = (
        MoveItConfigsBuilder("so100_moveit_config", package_name="so100_moveit_config")
        .robot_description_semantic(file_path="config/so100.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    kinematics_config = load_yaml(os.path.join(config_pkg, 'config', 'kinematics.yaml'))
    joint_limits_config = load_yaml(os.path.join(config_pkg, 'config', 'joint_limits.yaml'))

    # MoveIt always uses the full URDF (collision geometry needed for planning).
    # The ros2_control section is ignored by MoveIt.
    move_group_params = {
        'robot_description': sim_urdf,
        **moveit_config.to_dict(),
        'robot_description_kinematics': kinematics_config,
    }
    if 'robot_description_planning' not in move_group_params:
        move_group_params['robot_description_planning'] = {}
    move_group_params['robot_description_planning'].update({
        'joint_limits': joint_limits_config.get('joint_limits', {})
    })

    # ── Controller configs ────────────────────────────────────────────────────
    ros2_controllers_path = os.path.join(config_pkg, 'config', 'ros2_controllers.yaml')
    hardware_controllers_path = os.path.join(hardware_pkg, 'config', 'so100_hardware.yaml')

    # ── RViz config ──────────────────────────────────────────────────────────
    rviz_config = os.path.join(config_pkg, 'launch', 'so100_moveit.rviz')

    # ═══════════════════════════════════════════════════════════════════════════
    # NODES
    # ═══════════════════════════════════════════════════════════════════════════

    # ── Bridge (hardware mode only) ────────────────────────────────────────────
    # Starts as a regular action before ros2_control_node.
    # C++ plugin's on_activate retries connection for up to 10s.
    # PYTHONPATH is merged with existing env so lerobot package is discoverable.
    _cur_py = os.environ.get('PYTHONPATH', '')
    _new_py = (_cur_py + ':' if _cur_py else '') + '/home/ros/lerobot/src'
    bridge_process = ExecuteProcess(
        cmd=['/usr/bin/python3',
             hardware_pkg + '/../../lib/so100_hardware/so100_hardware_bridge.py',
             '--port', port,
             '--id', 'so100_bridge',
             '--plugin-mode',
             '--no-joint-states'],
        env={**os.environ, 'PYTHONPATH': _new_py},
        name='so100_bridge',
        output='screen',
        condition=IfCondition(use_hardware),
    )

    # ── ros2_control_node ────────────────────────────────────────────────────
    ros2_control_sim_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': sim_urdf},
            ros2_controllers_path,
        ],
        condition=UnlessCondition(use_hardware),
        output='screen',
    )
    ros2_control_hw_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': hw_urdf},
            hardware_controllers_path,
        ],
        condition=IfCondition(use_hardware),
        output='screen',
    )

    # ── robot_state_publisher ───────────────────────────────────────────────
    # Always uses the full URDF (visual meshes for RViz rendering).
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': sim_urdf}],
        output='screen',
    )

    # ── Controllers ─────────────────────────────────────────────────────────
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/controller_manager'],
        output='screen',
    )
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['so100_controller', '-c', '/controller_manager'],
        output='screen',
    )

    # ── move_group ───────────────────────────────────────────────────────────
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[move_group_params],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    # ── RViz ─────────────────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'robot_description': sim_urdf,
            'robot_description_semantic': robot_description_semantic,
            'robot_description_kinematics': kinematics_config,
        }],
    )

    # ── Static TF: world → base ──────────────────────────────────────────────
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_base_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'base'],
        output='screen',
    )

    # ── Cube state publisher ──
    cube_state_pub = Node(
        package='so100_hardware',
        executable='cube_state_publisher.py',
        name='cube_state_publisher',
        arguments=['--name', cube_name],
        output='screen',
    )

    # ═══════════════════════════════════════════════════════════════════════════
    # LAUNCH DESCRIPTION
    # ═══════════════════════════════════════════════════════════════════════════
    declare_use_hardware = DeclareLaunchArgument(
        'use_hardware', default_value='false',
        description='Set to true when SO100 hardware is connected',
    )
    declare_port = DeclareLaunchArgument(
        'port', default_value='/dev/ttyACM2',
        description='Serial port for SO100',
    )
    declare_robot_id = DeclareLaunchArgument(
        'robot_id', default_value='so100_bridge',
        description='Robot ID for lerobot calibration',
    )
    declare_cube_name = DeclareLaunchArgument(
        'cube_name', default_value='red_cube',
        description='Cube name for state tracking',
    )

    return LaunchDescription([
        # Instance registration (runs first, kills stale instances)
        OpaqueFunction(function=_register_on_launch),
        declare_use_hardware,
        declare_port,
        declare_robot_id,
        declare_cube_name,
        # Bridge starts first (hardware mode only)
        bridge_process,
        # ros2_control (conditional URDF)
        ros2_control_sim_node,
        ros2_control_hw_node,
        # Joint state controllers
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        # robot_state_publisher (always uses full URDF for mesh rendering)
        robot_state_pub,
        # MoveIt
        move_group_node,
        # RViz (always uses full URDF)
        rviz_node,
        # TF
        static_tf,
        # Cube state publisher
        cube_state_pub,
    ])
