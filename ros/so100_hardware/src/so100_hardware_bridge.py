#!/usr/bin/env python3
"""
SO100 Hardware Bridge — ros2_control ↔ lerobot API bridge.

Runs in the conda lerobot environment and bridges Unix socket communication
between the C++ ros2_control hardware interface (so100_hardware_interface.cpp)
and the lerobot Python API.

Socket protocol:
  C++ → Bridge: "STATE\n"         → Bridge responds: "POS p0 p1 ... pN\n"
  C++ → Bridge: "CMD p0 p1 ...\n" → Bridge responds: "ACK\n"
  C++ → Bridge: "OBSERVE\n"        → Bridge responds: "OBS pos_x pos_y pos_z yaw pitch roll gripper_pct\n"
  C++ → Bridge: "CUBE name\n"       → Bridge responds: "CUBE x y z grasped|resting\n"

Collision detection protocol:
  Bridge → Agent: "COLLISION joint_name ratio\n"  (via --collision-sock)

Usage:
    conda run -n lerobot python3 $(colcon find --prefix install so100_hardware) \
        /lib/so100_hardware/so100_hardware_bridge.py --port /dev/ttyACM1 --id so100_bridge
"""

import argparse
import atexit
import glob
import math
import os
import signal
import socket
import sys
import threading
import time
import traceback

# rclpy for /joint_states publisher (syncs real hardware state to MoveIt/RViz)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray

_debug = open("/tmp/bridge_debug2.log", "w", buffering=1)
def _d(msg):
    _debug.write(msg + "\n")
    _debug.flush()
atexit.register(_debug.close)

# Unit conversion: ros2_control uses radians; lerobot uses degrees
R2D = 180.0 / math.pi   # radians → degrees (for commands)
D2R = math.pi / 180.0   # degrees → radians (for state feedback)

# Import lerobot
from lerobot.robots.so_follower import SO100Follower, SO100FollowerConfig

# Forward kinematics via lerobot's placo-based RobotKinematics
# Uses calibrated URDF for accurate EE pose computation
_KIN_URDF_PATH = "/home/ros/lerobot/src/lerobot/skill/ros/so101/so101_new_calib.urdf"
_KIN_TARGET_FRAME = "gripper"   # gripper link frame (gripper_frame_joint child)
_kin_solver = None  # lazy singleton


def _get_kin_solver():
    """Lazily initialize RobotKinematics solver."""
    global _kin_solver
    if _kin_solver is None:
        from lerobot.model.kinematics import RobotKinematics
        _kin_solver = RobotKinematics(_KIN_URDF_PATH, target_frame_name=_KIN_TARGET_FRAME)
    return _kin_solver

SOCKET_PATH = "/tmp/so100_hardware.sock"

# Collision detection parameters
COLLISION_MONITOR_HZ = 50
COLLISION_CONSECUTIVE = 3       # consecutive violations before hard stop
COLLISION_NOTIFY_SOCK = "/tmp/so100_collision.sock"

# Per-joint collision thresholds — ratio below which collision is suspected
# Lower = more tolerant; higher = more sensitive
COLLISION_THRESHOLDS = {
    "shoulder_pan":  0.15,
    "shoulder_lift": 0.15,
    "elbow_flex":    0.12,   # elbow more prone to collision
    "wrist_flex":    0.12,
    "wrist_roll":    0.10,
    "gripper":       0.20,   # gripper contact is normal, relax threshold
}
DEFAULT_COLLISION_THRESHOLD = 0.15

# Joint order (must match URDF / ros2_controllers.yaml)
JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

# Joint limits — shared implementation from urdf_utils
from urdf_utils import load_urdf_limits as _load_urdf_limits, clamp_joints as _clamp_joints_impl
JOINT_LIMITS: dict[str, tuple[float, float]] = {}


def clamp_joints(joints: dict[str, float]) -> dict[str, float]:
    """Clamp all joint values to URDF physical limits. Logs warning when clamped."""
    clamped = {}
    for name, val in joints.items():
        lo, hi = JOINT_LIMITS.get(name, (-float("inf"), float("inf")))
        c = max(lo, min(hi, val))
        if c != val:
            direction = "below min" if val < lo else "above max"
            print(f"[so100_bridge] [物理限制] {name}={val:+.4f} rad 超出关节物理范围 [{lo:.4f}, {hi:.4f}]，"
                  f"已截断到 {c:+.4f} rad。此限制由硬件决定，不可随意修改！")
        clamped[name] = c
    return clamped


# URDF zero offset per joint:
#   - Arm joints (DEGREES mode): offset in radians (lerobot 0° = raw motor 2048 = URDF 0°)
#   - Gripper (RANGE_0_100 mode): offset in PERCENTAGE units on the 0-100 scale.
#     Physical near-closed = raw motor 2100 = lerobot 44.3%.
#     For URDF joint 0 rad = near-closed, offset = 44.3 percentage points.
URDF_ZERO_OFFSET = {
    "gripper": 44.3,   # pct: lerobot 44.3% (near-closed) → URDF 0 rad
}

# Joints whose URDF axis direction is opposite to the physical motor direction.
# Multiply by -1 when converting between URDF radian and lerobot degree.
# shoulder_lift: URDF origin rpy="-1.8 0 0" flips the X-axis.
# No sign flip needed for SO100: URDF positive direction matches motor positive.
URDF_SIGN_FLIP = {
    "shoulder_pan": -1.0,
}

# Global robot instance
robot = None
robot_lock = threading.Lock()
_running = False  # set by signal handler to break the accept loop

# Joint state (URDF radians).
# _hw_joints: set by DIRECT_CMD (and CMD in plugin-mode); returned by STATE; published to /bridge_joint_states.
_hw_joints = [0.0] * len(JOINT_NAMES)

# Per-client trace context (set by TRACEPARENT message before DIRECT_CMD)
_client_traceparent: dict = {}  # {thread_id: str}

# Collision suppression: DIRECT_CMD timestamp (real hardware only)
_direct_cmd_time: float = 0.0
DIRECT_CMD_SUPPRESS_S = 10.0

# Plugin mode flag: set by --plugin-mode CLI arg
_plugin_mode: bool = False

# Collision detection state (written by main thread, read by monitor thread)
# Units: degrees for arm joints, percentage (0-100) for gripper
_last_cmd_pos: dict = {}
_last_read_pos: dict = {}
_last_cmd_time: float = 0.0
_collision_lock = threading.Lock()
_collision_reported = False

# Shared URDF positions: written by _monitor_loop (after serial read),
# read by _js_publisher_loop (no serial access needed).
_latest_urdf_positions: dict = {}
_latest_urdf_lock = threading.Lock()

# Cube state (grasp tracking)
# Each cube: {"position": (x,y,z), "grasp_state": "resting"|"attached", "attached_since": float}
_cube_states: dict[str, dict] = {}
_cube_lock = threading.Lock()

# rclpy state for publishers (syncs real robot + cube state to MoveIt/agent)
_rclpy_node: "rclpy.node.Node" = None  # type: ignore
_js_publisher: "rclpy.node.Publisher" = None  # type: ignore
_cube_publisher: "rclpy.node.Publisher" = None  # type: ignore
_rclpy_initialized: bool = False


# ─────────────────────────────────────────────────────────────────────────────
# Collision monitoring
# ─────────────────────────────────────────────────────────────────────────────

def _monitor_loop():
    """Poll motor positions and detect collisions. Runs in a daemon thread."""
    global _collision_reported

    consecutive_violations = 0

    while _running:
        t0 = time.time()

        # Check if DIRECT_CMD suppress is active
        in_direct_cmd = (_direct_cmd_time > 0 and
                         (time.time() - _direct_cmd_time) < DIRECT_CMD_SUPPRESS_S)

        # Read current positions — ALWAYS read (even during DIRECT_CMD suppress)
        # so _latest_urdf_positions stays up-to-date for get_state() and publisher
        positions = {}
        with robot_lock:
            if robot is not None:
                try:
                    raw = robot.bus.sync_read("Present_Position", normalize=True)
                    positions = {k: float(v) for k, v in raw.items()}
                except Exception:
                    pass

        # Convert to URDF radians and share with _js_publisher_loop
        if positions:
            urdf = {}
            for name in JOINT_NAMES:
                offset = URDF_ZERO_OFFSET.get(name, 0.0)
                if name == "gripper":
                    # sync_read normalize=True for RANGE_0_100 returns [0, 100] directly.
                    pct = positions.get(name, 0.0)
                    urdf[name] = (pct - offset) * D2R
                    _d(f"[_monitor] {name}: raw={positions.get(name, 0.0):.4f} pct={pct:.2f}% urdf={urdf[name]:.4f} rad")
                else:
                    sign = URDF_SIGN_FLIP.get(name, 1.0)
                    urdf[name] = positions.get(name, 0.0) * D2R * sign
            with _latest_urdf_lock:
                _latest_urdf_positions.update(urdf)

        # Skip collision detection during DIRECT_CMD (arm is moving to far target)
        if in_direct_cmd:
            consecutive_violations = 0
            _collision_reported = False
            elapsed = time.time() - t0
            sleep_time = 1 / COLLISION_MONITOR_HZ - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
            continue

        with _collision_lock:
            cmd_pos = dict(_last_cmd_pos)

        if not positions:
            time.sleep(1 / COLLISION_MONITOR_HZ)
            continue

        # Store first reading as baseline
        for name in JOINT_NAMES:
            if name not in _last_read_pos:
                _last_read_pos[name] = positions.get(name, 0.0)

        # Check movement ratio
        violated = False
        ratios = []
        with _collision_lock:
            for name in JOINT_NAMES:
                curr = positions.get(name, 0.0)
                last_read = _last_read_pos.get(name, curr)
                last_cmd = cmd_pos.get(name, curr)

                actual_move = abs(curr - last_read)
                desired_move = abs(last_cmd - last_read)

                # Only check if we expected meaningful movement
                threshold = COLLISION_THRESHOLDS.get(name, DEFAULT_COLLISION_THRESHOLD)
                if desired_move > 1.0 and actual_move < desired_move * threshold:
                    violated = True
                    ratio = actual_move / desired_move if desired_move > 0 else 0.0
                    ratios.append((name, ratio))

                _last_read_pos[name] = curr

        if violated:
            consecutive_violations += 1
            if consecutive_violations >= COLLISION_CONSECUTIVE:
                _trigger_hard_stop(ratios)
                consecutive_violations = 0
        else:
            consecutive_violations = 0

        # Maintain polling rate
        elapsed = time.time() - t0
        sleep_time = 1 / COLLISION_MONITOR_HZ - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


def _trigger_hard_stop(ratios: list):
    """Freeze current positions and notify agent of collision."""
    global _collision_reported

    if _collision_reported:
        return

    _collision_reported = True
    print("[so100_bridge] COLLISION DETECTED — hard stop triggered")

    # Freeze: write current read position as goal
    with robot_lock:
        if robot is not None:
            try:
                frozen = {name: _last_read_pos.get(name, 0.0) for name in JOINT_NAMES}
                robot.bus.sync_write("Goal_Position", frozen, normalize=True)
                print(f"[so100_bridge] Positions frozen at: {frozen}")
            except Exception as e:
                print(f"[so100_bridge] Error during hard stop: {e}")

    # Notify agent via collision socket
    _notify_agent(ratios)

    # Reset so next command can clear the flag
    _collision_reported = False


def _notify_agent(ratios: list):
    """Broadcast collision event to agent via Unix socket.

    Format: "COLLISION joint ratio\n" (space-separated, ratio min = worst).
    If multiple joints violated, reports the one with smallest ratio (most severe).
    """
    if not ratios:
        return
    # Pick most severe collision (smallest ratio)
    name, ratio = min(ratios, key=lambda x: x[1])
    msg = f"COLLISION {name} {ratio:.3f}\n"
    try:
        if os.path.exists(COLLISION_NOTIFY_SOCK):
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
                sock.sendto(msg.encode("utf-8"), COLLISION_NOTIFY_SOCK)
                print(f"[so100_bridge] Collision notified: {msg.strip()}")
    except Exception as e:
        print(f"[so100_bridge] Failed to notify agent: {e}")


# ─────────────────────────────────────────────────────────────────────────────
# /joint_states publisher — syncs real hardware to MoveIt/RViz
# ─────────────────────────────────────────────────────────────────────────────

JS_PUBLISH_HZ = 30


def _js_publisher_loop():
    """Publish current joint positions to /bridge_joint_states at JS_PUBLISH_HZ Hz.

    Real hardware: reads from _latest_urdf_positions (shared by _monitor_loop).
    Sim mode: publishes from _hw_joints (actual control track set by DIRECT_CMD).
    Plugin mode: reduced rate (5Hz) since joint_state_broadcaster handles /joint_states.
    This thread NEVER accesses the serial port directly.
    """
    global _rclpy_node, _js_publisher, _running

    effective_hz = 5 if _plugin_mode else JS_PUBLISH_HZ

    while _running:
        t0 = time.time()

        if _js_publisher is None:
            time.sleep(1 / effective_hz)
            continue

        positions = []
        velocities = []

        if robot is not None:
            # Real hardware: use cached URDF positions from _monitor_loop
            with _latest_urdf_lock:
                cached = dict(_latest_urdf_positions)
            for name in JOINT_NAMES:
                positions.append(cached.get(name, 0.0))
            velocities = [0.0] * len(JOINT_NAMES)
        else:
            # Sim mode: publish from hardware track (_hw_joints)
            positions = list(_hw_joints)
            velocities = [0.0] * len(JOINT_NAMES)

        msg = JointState()
        msg.header.stamp = _rclpy_node.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.name = JOINT_NAMES
        msg.position = positions
        msg.velocity = velocities

        _js_publisher.publish(msg)

        elapsed = time.time() - t0
        sleep_time = 1 / effective_hz - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


def _publish_cube_state_loop():
    """
    Publish cube poses + grasp state to /cube/state at 10 Hz.
    Subscriber (agent/MoveIt) gets closed-loop cube feedback without polling the bridge socket.
    """
    global _rclpy_node, _cube_publisher, _running

    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Float32MultiArray

    rate = 10  # Hz
    while _running:
        t0 = time.time()
        try:
            with _cube_lock:
                cube_names = list(_cube_states.keys())

            for i, name in enumerate(cube_names):
                with _cube_lock:
                    if name not in _cube_states:
                        continue
                    cube = _cube_states[name]
                    pos = cube["position"]
                    state = cube["grasp_state"]

                # Publish cube world pose
                topic = f"/cube/{name}/pose"
                pub = _rclpy_node.create_publisher(PoseStamped, topic, qos_profile=1)
                msg = PoseStamped()
                msg.header.stamp = _rclpy_node.get_clock().now().to_msg()
                msg.header.frame_id = "world"
                msg.pose.position.x = pos[0]
                msg.pose.position.y = pos[1]
                msg.pose.position.z = pos[2]
                msg.pose.orientation.w = 1.0
                pub.publish(msg)
                _rclpy_node.destroy_publisher(pub)

                # Publish grasp status as float array [attached(1)|resting(0)]
                grasp_topic = f"/cube/{name}/grasp"
                gpub = _rclpy_node.create_publisher(Float32MultiArray, grasp_topic, qos_profile=1)
                gmsg = Float32MultiArray()
                gmsg.data = [1.0 if state == "attached" else 0.0]
                gpub.publish(gmsg)
                _rclpy_node.destroy_publisher(gpub)
        except Exception:
            pass

        elapsed = time.time() - t0
        sleep_time = 1 / rate - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


def _init_rclpy_joint_states():
    """Initialize rclpy node + /joint_states + cube state publishers. Called once in main()."""
    global _rclpy_node, _js_publisher, _cube_publisher, _rclpy_initialized

    if _rclpy_initialized:
        return

    rclpy.init()
    _rclpy_node = Node("so100_joint_state_broadcaster")
    _js_publisher = _rclpy_node.create_publisher(JointState, "/bridge_joint_states", qos_profile=10)
    _cube_publisher = _rclpy_node.create_publisher(Float32MultiArray, "/cube/all_poses", qos_profile=1)
    print(f"[so100_bridge] /bridge_joint_states publisher started ({JS_PUBLISH_HZ}Hz)")
    print(f"[so100_bridge] Cube state publisher started")
    _rclpy_initialized = True

    t = threading.Thread(target=lambda: rclpy.spin(_rclpy_node), daemon=True, name="js_publisher")
    t.start()

    tp = threading.Thread(target=_js_publisher_loop, daemon=True, name="js_publish_loop")
    tp.start()

    tc = threading.Thread(target=_publish_cube_state_loop, daemon=True, name="cube_publisher")
    tc.start()


# ─────────────────────────────────────────────────────────────────────────────
# Robot connection
# ─────────────────────────────────────────────────────────────────────────────

def _scan_serial_port() -> str | None:
    """Scan common serial port patterns and return first available.

    Searches: /dev/ttyUSB*, /dev/ttyACM*, /dev/tty.usbserial-*, /dev/tty.usbmodem*
    Returns port path or None if nothing found.
    """
    patterns = [
        "/dev/ttyACM*",
        "/dev/ttyUSB*",
        "/dev/tty.usbserial-*",
        "/dev/tty.usbmodem*",
    ]
    for pattern in patterns:
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def connect_robot(port: str, robot_id: str) -> SO100Follower:
    """Connect to SO100 and return robot instance.

    Redirects stdin from /dev/null during connect() to prevent interactive
    prompts from blocking the background bridge process. Calibration must be
    done beforehand (via launch.sh --hw which auto-detects and runs it).
    """
    config = SO100FollowerConfig(
        port=port,
        id=robot_id,
        use_degrees=True,  # lerobot uses degrees internally
    )
    bot = SO100Follower(config)
    print(f"[so100_bridge] Connecting to SO100 on {port}...")

    # Redirect stdin to /dev/null so input() prompts in calibrate() don't
    # block the background bridge. When calibration file exists, empty input
    # defaults to "use it". When it doesn't, calibration should have been
    # run interactively by launch.sh beforehand.
    import os as _os
    _stdin_fd = _os.dup(0)
    try:
        _devnull = _os.open(_os.devnull, _os.O_RDONLY)
        _os.dup2(_devnull, 0)
        _os.close(_devnull)
        bot.connect()
    finally:
        _os.dup2(_stdin_fd, 0)
        _os.close(_stdin_fd)

    if not bot.is_connected:
        raise RuntimeError(f"Failed to connect to SO100 on {port}")
    print(f"[so100_bridge] Robot connected. Motors: {list(bot.bus.motors.keys())}")
    print(f"[so100_bridge] Calibration available: {bot.is_calibrated}")

    # Get current positions before enabling torque.
    # get_observation() now returns normalized values (degrees for arm, pct for gripper).
    initial_obs = bot.get_observation()
    initial_positions = {}   # normalized values for sync_write(normalize=True)
    for name in JOINT_NAMES:
        key = f"{name}.pos"
        if key in initial_obs:
            initial_positions[name] = float(initial_obs[key])
    print(f"[so100_bridge] Initial positions (normalized): {initial_positions}")

    # Pre-load Goal_Position before configure() to prevent arm jump
    with bot.bus.torque_disabled():
        bot.bus.sync_write("Goal_Position", initial_positions, normalize=True)
    print(f"[so100_bridge] Position pre-loaded into motors")

    bot.configure()
    print(f"[so100_bridge] Motors configured")

    # Re-confirm position after configure()
    if initial_positions:
        bot.bus.sync_write("Goal_Position", initial_positions, normalize=True)
        print(f"[so100_bridge] Position re-confirmed after configure()")
    else:
        print("[so100_bridge] WARNING: No initial positions — arm may jump on torque re-enable")

    # Seed collision tracking state
    global _last_cmd_pos, _last_read_pos
    _last_cmd_pos = dict(initial_positions)
    _last_read_pos = dict(initial_positions)

    return bot


def _compute_ee_pose(joints_deg: dict) -> dict:
    """
    Compute end-effector pose from joint positions (degrees) using placo FK.

    Returns:
        {x, y, z, yaw, pitch, roll} in meters/radians (world frame)
    """
    try:
        import numpy as np
        kin = _get_kin_solver()
        q = np.array([joints_deg.get(n, 0.0) for n in kin.joint_names], dtype=float)
        T = kin.forward_kinematics(q)
        pos = T[:3, 3]
        r = T[:3, :3]
        # Extract Euler ZYX
        yaw = math.atan2(r[1, 0], r[0, 0])
        pitch = math.asin(-r[2, 0])
        roll = math.atan2(r[2, 1], r[2, 2])
        return {
            "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]),
            "yaw": float(yaw), "pitch": float(pitch), "roll": float(roll),
        }
    except Exception as e:
        return {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "pitch": 0.0, "roll": 0.0, "error": str(e)}


def _update_cube_grasp(ee_pose: dict, gripper_pct: float):
    """
    Update cube grasp states based on current gripper position and EE pose.
    Called whenever the gripper closes (gripper_pct drops below GRASP_THRESHOLD).

    When a cube is first grasped, its world position is set to the EE position,
    so subsequent get_cube_state calls report where the cube actually is
    (not where it was before pickup).
    """
    with _cube_lock:
        for name, cube in _cube_states.items():
            if cube["grasp_state"] == "resting":
                # Check if EE is near the cube
                dx = ee_pose["x"] - cube["position"][0]
                dy = ee_pose["y"] - cube["position"][1]
                dz = ee_pose["z"] - cube["position"][2]
                dist = math.sqrt(dx*dx + dy*dy + dz*dz)
                GRASP_REACH = 0.06  # 6cm — EE must be within this distance to grasp
                if dist < GRASP_REACH:
                    # Fix cube position at EE: the cube is now "held" at the gripper
                    cube["position"] = (ee_pose["x"], ee_pose["y"], ee_pose["z"])
                    cube["grasp_state"] = "attached"
                    cube["attached_since"] = time.time()
                    print(f"[so100_bridge] Cube '{name}' grasped! ee=({ee_pose['x']:.3f},{ee_pose['y']:.3f},{ee_pose['z']:.3f}) dist={dist:.3f}m")


def _update_cube_release(ee_pose: dict, gripper_pct: float):
    """
    Release a cube when the gripper opens far enough.
    The cube drops at the EE position minus a small downward offset.
    """
    with _cube_lock:
        for name, cube in _cube_states.items():
            if cube["grasp_state"] == "attached":
                # Gripper considered "open" if above 50%
                if gripper_pct > 50.0:
                    # Drop cube: place it at EE with small downward offset
                    cube["position"] = (ee_pose["x"], ee_pose["y"], ee_pose["z"] - 0.015)
                    cube["grasp_state"] = "resting"
                    cube["attached_since"] = None
                    print(f"[so100_bridge] Cube '{name}' released at ee=({ee_pose['x']:.3f},{ee_pose['y']:.3f},{ee_pose['z']:.3f})")


def cube_state(cube_name: str) -> dict:
    """
    Return the state of a tracked cube.

    Args:
        cube_name: Name of the cube (e.g. "target_cube")

    Returns:
        {
            "position": (x, y, z),     # world frame, meters
            "grasp_state": "resting" | "attached",
            "attached_since": float | None,
            "ee_pose": {x,y,z,yaw,pitch,roll} | None,
            "gripper_pct": float,
        }
    """
    global robot
    try:
        # Get current EE pose
        with robot_lock:
            obs = robot.get_observation()
        joints_deg = {n: float(obs.get(f"{n}.pos", 0.0)) for n in JOINT_NAMES}
        ee_pose = _compute_ee_pose(joints_deg)

        # Get gripper state
        gripper_val = float(obs.get("gripper.pos", 0.0))  # lerobot pct
        gripper_pct = float(gripper_val)   # already in 0-100 range

        # Update grasp/release based on current gripper position
        if gripper_pct < 20.0:
            _update_cube_grasp(ee_pose, gripper_pct)
        else:
            _update_cube_release(ee_pose, gripper_pct)

        # Get cube state
        with _cube_lock:
            if cube_name not in _cube_states:
                return {
                    "position": None, "grasp_state": "unknown",
                    "ee_pose": ee_pose, "gripper_pct": gripper_pct,
                }
            cube = dict(_cube_states[cube_name])

        return {
            "position": cube["position"],
            "grasp_state": cube["grasp_state"],
            "attached_since": cube.get("attached_since"),
            "ee_pose": ee_pose,
            "gripper_pct": gripper_pct,
        }
    except Exception as e:
        return {"position": None, "grasp_state": "error", "error": str(e)}


# ─────────────────────────────────────────────────────────────────────────────
# Socket protocol
# ─────────────────────────────────────────────────────────────────────────────

def get_state() -> str:
    """Read current joint positions and return socket response string.

    Uses cached URDF positions from _monitor_loop (no serial port access).
    """
    global robot

    if robot is None:
        # Sim mode: return actual hardware track (DIRECT_CMD position)
        resp = "POS " + " ".join(f"{p:.6f}" for p in _hw_joints)
        resp += " VEL 0.0 0.0 0.0 0.0 0.0 0.0\n"
        return resp

    # Real hardware: use cached positions (no serial read needed)
    with _latest_urdf_lock:
        cached = dict(_latest_urdf_positions)
    positions = [cached.get(name, 0.0) for name in JOINT_NAMES]

    resp = "POS " + " ".join(f"{p:.6f}" for p in positions)
    resp += " VEL 0.0 0.0 0.0 0.0 0.0 0.0\n"
    return resp


def execute_command(positions_str: str) -> bool:
    """Parse and execute a position command. Returns True on success."""
    global robot, _last_cmd_pos, _last_cmd_time

    if robot is None:
        # Sim mode: update joints
        try:
            parts = positions_str.strip().split()
            if len(parts) >= len(JOINT_NAMES):
                # Plugin mode: CMD updates _hw_joints so STATE reflects CMD position.
                # Non-plugin sim mode: CMD goes to mock_components — _hw_joints unchanged.
                if _plugin_mode:
                    for i in range(len(JOINT_NAMES)):
                        _hw_joints[i] = float(parts[i])
                tp = _client_traceparent.get(threading.current_thread().ident, "")
                _d(f"[CMD/SIM] trace={tp} hw_joints: {_hw_joints}")
            return True
        except Exception:
            return False

    try:
        parts = positions_str.strip().split()
        if len(parts) < len(JOINT_NAMES):
            print(f"[so100_bridge] CMD: not enough positions (got {len(parts)}, expected {len(JOINT_NAMES)})")
            return False

        # ros2_control sends radians; lerobot uses degrees (arm) or percentage (gripper)
        # Clamp to URDF joint limits first
        urdf_rads = {JOINT_NAMES[i]: float(parts[i]) for i in range(len(JOINT_NAMES))}
        urdf_rads = clamp_joints(urdf_rads)
        goal_vals = {}
        for name, urdf_rad in urdf_rads.items():
            offset = URDF_ZERO_OFFSET.get(name, 0.0)
            if name == "gripper":
                pct = urdf_rad * R2D + offset
                pct = max(0.0, min(100.0, pct))  # clamp to servo range
                goal_vals[name] = pct
                _d(f"[CMD] {name}: urdf={urdf_rad:+.4f} rad pct={pct:+.2f}%")
            else:
                # Apply sign flip for joints whose URDF axis differs from motor direction
                sign = URDF_SIGN_FLIP.get(name, 1.0)
                lerobot_deg = urdf_rad * R2D * sign
                goal_vals[name] = lerobot_deg
                _d(f"[CMD] {name}: urdf={urdf_rad:+.4f} rad lerobot={lerobot_deg:+.2f}° (sign={sign})")

        with robot_lock:
            try:
                # On real hardware: suppress CMD writes while DIRECT_CMD is settling
                # (CMD from ros2_control at 100Hz would overwrite DIRECT_CMD target)
                # In plugin mode, C++ plugin handles CMD continuously — no suppression needed
                if robot is not None and _direct_cmd_time > 0 and not _plugin_mode:
                    suppress_remaining = DIRECT_CMD_SUPPRESS_S - (time.time() - _direct_cmd_time)
                    if suppress_remaining > 0:
                        _d(f"[CMD] suppressed (DIRECT_CMD settling, {suppress_remaining:.1f}s left)")
                        with _collision_lock:
                            _last_cmd_pos = goal_vals
                            _last_cmd_time = time.time()
                        return True
                _d(f"[CMD] calling sync_write Goal_Position: {goal_vals}")
                robot.bus.sync_write("Goal_Position", goal_vals, normalize=True)
                _d(f"[CMD] sync_write completed without error")
                errors = []
            except Exception as e:
                _d(f"[CMD] sync_write EXCEPTION: {e}")
                errors = [str(e)]
                print(f"[so100_bridge] Motor write errors: {errors}")

        with _collision_lock:
            _last_cmd_pos = goal_vals
            _last_cmd_time = time.time()

        return len(errors) == 0

    except Exception as e:
        print(f"[so100_bridge] Error executing command: {e}")
        traceback.print_exc()
        return False


def execute_direct_command(positions_str: str) -> bool:
    """Execute a direct position command (from sim_executor), bypassing trajectory suppression."""
    global robot, _last_cmd_pos, _last_cmd_time

    if robot is None:
        # Sim mode: update hardware track (actual control position)
        try:
            parts = positions_str.strip().split()
            if len(parts) >= len(JOINT_NAMES):
                for i in range(len(JOINT_NAMES)):
                    _hw_joints[i] = float(parts[i])
                tp = _client_traceparent.get(threading.current_thread().ident, "")
                _d(f"[DIRECT_CMD/SIM] trace={tp} hw_joints: {_hw_joints}")
            return True
        except Exception:
            return False

    try:
        parts = positions_str.strip().split()
        if len(parts) < len(JOINT_NAMES):
            print(f"[so100_bridge] DIRECT_CMD: not enough positions (got {len(parts)}, expected {len(JOINT_NAMES)})")
            return False

        # Clamp to URDF joint limits first
        urdf_rads = {JOINT_NAMES[i]: float(parts[i]) for i in range(len(JOINT_NAMES))}
        urdf_rads = clamp_joints(urdf_rads)
        goal_vals = {}
        tp = _client_traceparent.get(threading.current_thread().ident, "")
        for name, urdf_rad in urdf_rads.items():
            offset = URDF_ZERO_OFFSET.get(name, 0.0)
            if name == "gripper":
                pct = urdf_rad * R2D + offset
                pct = max(0.0, min(100.0, pct))  # clamp to servo range
                goal_vals[name] = pct
                _d(f"[DIRECT_CMD] trace={tp} {name}: urdf={urdf_rad:+.4f} rad pct={pct:+.2f}%")
            else:
                sign = URDF_SIGN_FLIP.get(name, 1.0)
                lerobot_deg = urdf_rad * R2D * sign
                goal_vals[name] = lerobot_deg
                _d(f"[DIRECT_CMD] trace={tp} {name}: urdf={urdf_rad:+.4f} rad lerobot={lerobot_deg:+.2f}° (sign={sign})")

        with robot_lock:
            try:
                robot.bus.sync_write("Goal_Position", goal_vals, normalize=True)
                errors = []
            except Exception as e:
                errors = [str(e)]
                print(f"[so100_bridge] Motor write errors: {errors}")

        with _collision_lock:
            _last_cmd_pos = goal_vals
            _last_cmd_time = time.time()

        return len(errors) == 0

    except Exception as e:
        print(f"[so100_bridge] Error executing direct command: {e}")
        traceback.print_exc()
        return False


def handle_client(client_sock: socket.socket, addr):
    """Handle commands from the C++ ros2_control hardware interface."""
    buf = ""

    try:
        _d(f"[so100_bridge] Client connected from {addr}")
        while True:
            data = client_sock.recv(256)
            if not data:
                break

            buf += data.decode("utf-8")

            # Process complete lines
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.strip()
                if not line:
                    continue

                if line == "STATE":
                    resp = get_state()
                    if resp:
                        client_sock.sendall(resp.encode("utf-8"))
                    else:
                        client_sock.sendall(b"ERR\n")

                elif line == "HW_STATUS":
                    # Hardware connection status: CONNECTED (real robot) or SIM_FALLBACK
                    if robot is not None:
                        client_sock.sendall(b"HW_CONNECTED\n")
                    else:
                        client_sock.sendall(b"HW_SIM_FALLBACK\n")

                elif line.startswith("CMD "):
                    positions_str = line[4:]
                    ok = execute_command(positions_str)
                    client_sock.sendall(b"ACK\n" if ok else b"ERR\n")

                elif line.startswith("TRACEPARENT "):
                    # W3C Trace Context propagation: set trace context for this client
                    _client_traceparent[threading.current_thread().ident] = line[12:].strip()
                    client_sock.sendall(b"ACK\n")

                elif line.startswith("DIRECT_CMD "):
                    # Direct command from sim_executor — writes to hardware track
                    global _direct_cmd_time, _collision_reported
                    _direct_cmd_time = time.time()
                    _collision_reported = False  # allow new movement
                    positions_str = line[11:]
                    ok = execute_direct_command(positions_str)
                    client_sock.sendall(b"ACK\n" if ok else b"ERR\n")

                elif line == "OBSERVE":
                    # Return EE pose + gripper state (for cube tracking / closed-loop feedback)
                    try:
                        with robot_lock:
                            obs = robot.get_observation()
                        joints_deg = {n: float(obs.get(f"{n}.pos", 0.0)) for n in JOINT_NAMES}
                        ee = _compute_ee_pose(joints_deg)
                        gripper_pct = float(obs.get("gripper.pos", 0.0))
                        resp = (f"OBS {ee['x']:.4f} {ee['y']:.4f} {ee['z']:.4f} "
                                f"{ee['yaw']:.4f} {ee['pitch']:.4f} {ee['roll']:.4f} "
                                f"{gripper_pct:.2f}\n")
                        client_sock.sendall(resp.encode("utf-8"))
                    except Exception as e:
                        client_sock.sendall(b"ERR\n")

                elif line.startswith("CUBE "):
                    # CUBE cube_name [x y z] — track or query a cube
                    # CUBE name          → query state (updates grasp first)
                    # CUBE name x y z    → set cube position
                    parts = line[5:].strip().split()
                    if not parts:
                        client_sock.sendall(b"ERR\n")
                    else:
                        cube_name = parts[0]
                        # First update grasp/release based on current robot state
                        try:
                            with robot_lock:
                                obs = robot.get_observation()
                            joints_deg = {n: float(obs.get(f"{n}.pos", 0.0)) for n in JOINT_NAMES}
                            ee = _compute_ee_pose(joints_deg)
                            gripper_pct = float(obs.get("gripper.pos", 0.0))
                            if gripper_pct < 20.0:
                                _update_cube_grasp(ee, gripper_pct)
                            else:
                                _update_cube_release(ee, gripper_pct)
                        except Exception:
                            pass

                        with _cube_lock:
                            if len(parts) >= 4:
                                # Set cube position
                                try:
                                    pos = (float(parts[1]), float(parts[2]), float(parts[3]))
                                    _cube_states[cube_name] = {
                                        "position": pos,
                                        "grasp_state": "resting",
                                        "attached_since": None,
                                    }
                                    resp = f"CUBE {pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f} resting\n"
                                    client_sock.sendall(resp.encode("utf-8"))
                                except Exception:
                                    client_sock.sendall(b"ERR\n")
                            elif cube_name in _cube_states:
                                cube = _cube_states[cube_name]
                                pos = cube["position"]
                                state = cube["grasp_state"]
                                resp = f"CUBE {pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f} {state}\n"
                                client_sock.sendall(resp.encode("utf-8"))
                            else:
                                client_sock.sendall(b"CUBE unknown\n")

                else:
                    client_sock.sendall(b"ERR\n")

    except (ConnectionResetError, BrokenPipeError):
        _d(f"[so100_bridge] Client {addr} disconnected")
    except Exception as e:
        _d(f"[so100_bridge] Error handling client: {e}")
    finally:
        client_sock.close()


def cleanup_sockets():
    """Remove stale socket files."""
    for path in (SOCKET_PATH, COLLISION_NOTIFY_SOCK):
        try:
            os.remove(path)
        except FileNotFoundError:
            pass


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    global COLLISION_NOTIFY_SOCK
    # Redirect stdout/stderr to debug log to prevent BrokenPipeError when
    # the bridge is launched via piped output (e.g. | head -20)
    import sys as _sys
    _log_path = "/tmp/so100_bridge_stdout.log"
    try:
        _sys.stdout = open(_log_path, "a", buffering=1)
        _sys.stderr = _sys.stdout
    except Exception:
        pass

    parser = argparse.ArgumentParser(description="SO100 ros2_control hardware bridge")
    parser.add_argument(
        "--socket-path",
        default=SOCKET_PATH,
        help="Unix socket path for ros2_control communication",
    )
    parser.add_argument(
        "--collision-sock",
        default=COLLISION_NOTIFY_SOCK,
        help="Unix socket path for collision notification to agent",
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyACM1",
        help="Serial port for SO100 (e.g. /dev/ttyACM1)",
    )
    parser.add_argument(
        "--id",
        default="so100_bridge",
        help="Robot ID for calibration lookup",
    )
    parser.add_argument(
        "--no-robot",
        action="store_true",
        help="Run without connecting to real hardware (simulation mode)",
    )
    parser.add_argument(
        "--no-collision",
        action="store_true",
        help="Disable collision detection",
    )
    parser.add_argument(
        "--no-joint-states",
        action="store_true",
        help="Disable /joint_states publishing (useful if ros2_control broadcaster is active)",
    )
    parser.add_argument(
        "--plugin-mode",
        action="store_true",
        help="Bridge is driven by C++ ros2_control plugin (CMD updates _hw_joints, "
             "no DIRECT_CMD suppression, reduced /bridge_joint_states rate)",
    )
    args = parser.parse_args()

    global robot, _running, _plugin_mode, JOINT_LIMITS

    # Load joint limits from URDF
    _urdf_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..",
        "share", "so100_hardware", "config", "so100_sim_visual_urdf.urdf")
    if not os.path.exists(_urdf_path):
        _urdf_path = "/home/ros/lerobot/src/lerobot/skill/ros/install/so100_hardware/share/so100_hardware/config/so100_sim_visual_urdf.urdf"
    JOINT_LIMITS = _load_urdf_limits(_urdf_path)
    print(f"[so100_bridge] Joint limits loaded from URDF ({len(JOINT_LIMITS)} joints):")
    for jname, (lo, hi) in JOINT_LIMITS.items():
        print(f"  {jname}: [{lo:.4f}, {hi:.4f}] rad")
    _plugin_mode = args.plugin_mode
    _running = False

    # Remove stale sockets
    cleanup_sockets()

    # Connect to robot
    if args.no_robot:
        print("[so100_bridge] Simulation mode (no hardware)")
        robot = None
    else:
        # Auto-detect serial port if default doesn't exist
        port = args.port
        if not os.path.exists(port):
            auto_port = _scan_serial_port()
            if auto_port:
                print(f"[so100_bridge] Auto-detected serial port: {auto_port}")
                port = auto_port
            else:
                print(f"[so100_bridge] WARNING: {port} not found and no other serial ports detected")
        try:
            robot = connect_robot(port, args.id)
        except Exception as e:
            print(f"[so100_bridge] FATAL: Cannot connect to robot: {e}")
            print("[so100_bridge] Falling back to simulation mode")
            robot = None

    # Start /bridge_joint_states publisher (syncs actual position to agent/MoveIt/RViz)
    _running = True  # must be True before launching publisher threads
    if not args.no_joint_states:
        _init_rclpy_joint_states()

    # Create main Unix socket server for ros2_control
    server_sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server_sock.bind(args.socket_path)
    server_sock.listen(5)
    os.chmod(args.socket_path, 0o666)
    print(f"[so100_bridge] Socket server listening on {args.socket_path}")

    # Start collision monitor thread (daemon — auto-terminates on exit)
    if not args.no_collision and robot is not None:
        t = threading.Thread(target=_monitor_loop, daemon=True, name="collision_monitor")
        t.start()
        print(f"[so100_bridge] Collision monitor started ({COLLISION_MONITOR_HZ}Hz)")
        # Collision notifications sent via _notify_agent() using temporary DGRAM sockets
        # to COLLISION_NOTIFY_SOCK. Agent (so100_tools) binds to receive them.
    else:
        print("[so100_bridge] Collision detection disabled")

    # Handle signals
    def shutdown(signum, frame):
        global robot, _running
        print("[so100_bridge] Shutting down...")
        _running = False
        if robot is not None:
            try:
                if robot.is_connected:
                    robot.disconnect()
            except Exception:
                pass
        if _rclpy_initialized and _rclpy_node is not None:
            try:
                _rclpy_node.destroy_node()
                rclpy.shutdown()
            except Exception:
                pass
        try:
            server_sock.close()
        except Exception:
            pass
        cleanup_sockets()
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    print("[so100_bridge] Bridge ready. Waiting for ros2_control connection...")

    def _accept_loop():
        """Run in the main thread; spawns a handler thread for each client."""
        while _running:
            try:
                client_sock, addr = server_sock.accept()
                t = threading.Thread(target=handle_client, args=(client_sock, addr), daemon=True)
                t.start()
            except OSError:
                break  # socket closed

    try:
        _accept_loop()
    except KeyboardInterrupt:
        pass
    finally:
        if robot is not None:
            try:
                if robot.is_connected:
                    robot.disconnect()
            except Exception:
                pass
        cleanup_sockets()


if __name__ == "__main__":
    main()
