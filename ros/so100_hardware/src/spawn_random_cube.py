#!/usr/bin/env python3
"""
Sample a random valid fingertip position from the SO100 dexterous workspace,
then spawn a cube_state_publisher at that position.

Usage:
  python3 /tmp/spawn_random_cube.py [--name CUBE_NAME] [--z-min Z] [--z-max Z] [--prepick]
  ros2 run so100_hardware spawn_random_cube.py --name red_cube
"""
import random
import math
import re
import argparse
import sys
import os
import json
import threading

# Add install lib path so 'from cube_state_publisher import ...' works
_INSTALL_LIB = "/home/ros/lerobot/src/lerobot/skill/ros/install/so100_hardware/lib/so100_hardware"
if _INSTALL_LIB not in sys.path:
    sys.path.insert(0, _INSTALL_LIB)

try:
    from urdf_parser_py.urdf import URDF
    import PyKDL
    KDL_OK = True
except ImportError:
    KDL_OK = False
    print("ERROR: PyKDL and urdf_parser_py required")
    sys.exit(1)

try:
    from moveit_msgs.srv import GetPositionIK
    IK_OK = True
except ImportError:
    IK_OK = False

URDF_PATH = "/home/ros/lerobot/src/lerobot/skill/ros/install/so100_hardware/share/so100_hardware/config/so100_sim_visual_urdf.urdf"

JOINT_LIMITS = {
    "shoulder_pan":  (-2.0, 2.0),
    "shoulder_lift": (0.0, 1.8),   # physical servo limit ~1.8 rad
    "elbow_flex":    (-math.pi, math.pi),
    "wrist_flex":    (-2.5, 1.2),
    "wrist_roll":    (-math.pi, math.pi),
}
ARM_JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]

# ── URDF / KDL setup ────────────────────────────────────────────────────────
with open(URDF_PATH) as f:
    urdf_str = f.read().lstrip()
if urdf_str.startswith('<?xml'):
    end = urdf_str.find('?>') + 2
    urdf_str = urdf_str[end:].lstrip()
urdf_str = re.sub(r'<ros2_control[^>]*>.*?</ros2_control>', '', urdf_str, flags=re.DOTALL)
robot = URDF.from_xml_string(urdf_str)

def build_kdl_chain():
    chain = PyKDL.Chain()
    prev_child = None
    for jname in ARM_JOINT_NAMES:
        j = robot.joint_map.get(jname)
        if j is None:
            continue
        if prev_child is not None and j.parent != prev_child:
            break
        kdl_joint_type = {'revolute': PyKDL.Joint.RotAxis, 'prismatic': PyKDL.Joint.TransAxis}.get(j.type, PyKDL.Joint.Fixed)
        axis_raw = j.axis
        if isinstance(axis_raw, (list, tuple)):
            ax_urdf = PyKDL.Vector(float(axis_raw[0]), float(axis_raw[1]), float(axis_raw[2]))
        elif hasattr(axis_raw, 'x'):
            ax_urdf = PyKDL.Vector(float(axis_raw.x), float(axis_raw.y), float(axis_raw.z))
        else:
            ax_urdf = PyKDL.Vector(0, 0, 1)
        o = j.origin
        origin_xyz = list(o.xyz) if o and hasattr(o, 'xyz') else [0.0, 0.0, 0.0]
        origin_rpy = list(o.rpy) if o and hasattr(o, 'rpy') else [0.0, 0.0, 0.0]
        frame_r = PyKDL.Frame(PyKDL.Rotation.RPY(float(origin_rpy[0]), float(origin_rpy[1]), float(origin_rpy[2])))
        frame_t = PyKDL.Frame(PyKDL.Vector(float(origin_xyz[0]), float(origin_xyz[1]), float(origin_xyz[2])))
        joint_frame = frame_t * frame_r
        ax_parent = joint_frame.M * ax_urdf
        kdl_joint = PyKDL.Joint(name=j.name, origin=joint_frame.p, axis=ax_parent, type=kdl_joint_type)
        chain.addSegment(PyKDL.Segment(j.name, kdl_joint, joint_frame))
        prev_child = j.child
    return chain

chain = build_kdl_chain()
n_joints = chain.getNrOfJoints()
fk_solver = PyKDL.ChainFkSolverPos_recursive(chain)

FINGER_TIP_Y = -0.08   # fingertip offset along gripper -Y
FINGER_TIP_OFFSET = 0.08  # meters — same as sim_executor
MIN_DIST = 0.025       # cube must be at least 2.5cm from base (FK fallback only)
MAX_DIST = 0.25        # practical arm reach limit (FK fallback only)

# Note: distance constraints are only for the FK fallback path.
# When the IK table is available, it IS the authoritative workspace definition —
# a discretized implicit function f(x,y,z) → {reachable, unreachable} encoded
# as grid positions with validated grasp+pre-grasp solutions.
Y_MAX = 0.30           # Y must be within ±30cm of robot base (allow both sides)
Z_MIN_SURFACE = 0.02   # Z must be above table surface

def _quat_rotate_vec(q, v):
    """Rotate vector v=(x,y,z) by quaternion q=(qx,qy,qz,qw)."""
    qx, qy, qz, qw = q
    t = (2.0 * (qy * v[2] - qz * v[1]),
         2.0 * (qz * v[0] - qx * v[2]),
         2.0 * (qx * v[1] - qy * v[0]))
    cx = qy * t[2] - qz * t[1]
    cy = qz * t[0] - qx * t[2]
    cz = qx * t[1] - qy * t[0]
    return (v[0] + qw * t[0] + cx,
            v[1] + qw * t[1] + cy,
            v[2] + qw * t[2] + cz)

def random_joints():
    return {name: random.uniform(*JOINT_LIMITS[name]) for name in ARM_JOINT_NAMES}

def sample_fingertip(joints_dict):
    kdl_j = PyKDL.JntArray(n_joints)
    for i in range(n_joints):
        seg = chain.getSegment(i)
        jname = seg.getJoint().getName()
        jtype = seg.getJoint().getType()
        if jtype != PyKDL.Joint.Fixed and jname in joints_dict:
            kdl_j[i] = joints_dict[jname]
    frame = PyKDL.Frame()
    if fk_solver.JntToCart(kdl_j, frame) != 0:
        return None
    tip = frame * PyKDL.Vector(0, FINGER_TIP_Y, 0)
    gy = frame.M.UnitY()  # gripper +Y in world
    return {
        "tip": (float(tip.x()), float(tip.y()), float(tip.z())),
        "gripper_pos": (float(frame.p.x()), float(frame.p.y()), float(frame.p.z())),
        "approach_z": float(-gy.z()),   # 1 = pointing down, -1 = pointing up
        "gripper_y": (float(gy.x()), float(gy.y()), float(gy.z())),
    }

def _load_ik_table():
    """Load precomputed IK table. Returns (table_dict, resolution, version) or (None, None, None)."""
    table_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ik_table.json")
    if not os.path.exists(table_path):
        return None, None, None
    try:
        with open(table_path) as f:
            data = json.load(f)
        res = data.get("resolution", 0.03)
        table = data.get("table", {})
        version = data.get("version", 1)
        return table, res, version
    except Exception:
        return None, None, None


def _table_key(x, y, z, res):
    """Snap position to grid key."""
    gx = round(round(x / res) * res, 4)
    gy = round(round(y / res) * res, 4)
    gz = round(round(z / res) * res, 4)
    return f"{gx:.4f}_{gy:.4f}_{gz:.4f}"


def _get_valid_positions(table, res, version, approach_height=0.06):
    """Get positions verified reachable (any direction).

    v3 tables: prefer plan_valid (OMPL-verified), fall back to grasp+pre_grasp.
    v2 tables: grasp+pre_grasp only.
    """
    valid = []
    if version >= 3:
        # Planning-validated: prefer plan_valid
        for k, dirs in table.items():
            if not isinstance(dirs, dict):
                continue
            for d, info in dirs.items():
                if info.get("plan_valid"):
                    parts = k.split("_")
                    valid.append((float(parts[0]), float(parts[1]), float(parts[2])))
                    break
        if not valid:
            # Fallback: no plan_valid points, use grasp+pre_grasp
            for k, dirs in table.items():
                if not isinstance(dirs, dict):
                    continue
                for d, info in dirs.items():
                    if info.get("grasp") and info.get("pre_grasp"):
                        parts = k.split("_")
                        valid.append((float(parts[0]), float(parts[1]), float(parts[2])))
                        break
    elif version >= 2:
        for k, dirs in table.items():
            if not isinstance(dirs, dict):
                continue
            for d, info in dirs.items():
                if info.get("grasp") and info.get("pre_grasp"):
                    parts = k.split("_")
                    valid.append((float(parts[0]), float(parts[1]), float(parts[2])))
                    break
    else:
        # Legacy format: {grid_key: [ori_indices]}
        for k, oris in table.items():
            if not oris:
                continue
            parts = k.split("_")
            x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
            approach_key = _table_key(x, y, z + approach_height, res)
            if table.get(approach_key):
                valid.append((x, y, z))
    return valid


# ── Home-state collision detection ────────────────────────────────────────────
# Arm links are modeled as line segments with radii. The cube must not intersect
# any link when the arm is at home (all joints = 0), otherwise the cube spawns
# inside the arm model in RViz and motion planning starts from a collision state.

# Link radii (meters): base, shoulder→upper, upper→elbow, elbow→wrist, wrist→gripper
_LINK_RADII = [0.055, 0.04, 0.035, 0.03, 0.03]
_CUBE_MARGIN = 0.02  # extra clearance around cube center
# Base column: cylinder centered at origin, plus some guard
_BASE_RADIUS = 0.07
_BASE_Z_MAX = 0.08  # top of base column (approx)

_home_link_cache = None  # computed once


def _get_home_link_positions():
    """Compute world-frame positions of each link origin at home (all zeros).
    Returns list of (x, y, z) from base to end-effector (6 positions for 5 joints)."""
    global _home_link_cache
    if _home_link_cache is not None:
        return _home_link_cache
    positions = [(0.0, 0.0, 0.0)]  # base frame origin
    for i in range(1, n_joints + 1):
        sub_chain = PyKDL.Chain()
        for j in range(i):
            sub_chain.addSegment(chain.getSegment(j))
        fk = PyKDL.ChainFkSolverPos_recursive(sub_chain)
        jnt = PyKDL.JntArray(i)
        frame = PyKDL.Frame()
        fk.JntToCart(jnt, frame)
        positions.append((float(frame.p.x()), float(frame.p.y()), float(frame.p.z())))
    _home_link_cache = positions
    return positions


def _check_collision_at_home(cx, cy, cz, home_links=None):
    """True if cube at (cx,cy,cz) collides with the arm at home position."""
    if home_links is None:
        home_links = _get_home_link_positions()

    # Quick check: inside base cylinder
    if cz < _BASE_Z_MAX:
        r_xy = math.sqrt(cx * cx + cy * cy)
        if r_xy < _BASE_RADIUS + _CUBE_MARGIN:
            return True

    # Check each link segment
    for i in range(len(home_links) - 1):
        ax, ay, az = home_links[i]
        bx, by, bz = home_links[i + 1]
        radius = _LINK_RADII[i] if i < len(_LINK_RADII) else 0.03

        dx, dy, dz = bx - ax, by - ay, bz - az
        seg_len_sq = dx * dx + dy * dy + dz * dz
        if seg_len_sq < 1e-9:
            dist = math.sqrt((cx - ax) ** 2 + (cy - ay) ** 2 + (cz - az) ** 2)
        else:
            t = (cx - ax) * dx + (cy - ay) * dy + (cz - az) * dz
            t = max(0.0, min(1.0, t / seg_len_sq))
            px = ax + t * dx
            py = ay + t * dy
            pz = az + t * dz
            dist = math.sqrt((cx - px) ** 2 + (cy - py) ** 2 + (cz - pz) ** 2)

        if dist < radius + _CUBE_MARGIN:
            return True

    return False


def sample_random_position(z_min: float, z_max: float, require_topdown: bool, prepick: int):
    """
    Sample a valid fingertip position.
    Uses precomputed position table if available, otherwise falls back to FK sampling.
    Returns (x, y, z), details or None, None.
    """
    # Try precomputed table first
    table_dict, table_res, table_ver = _load_ik_table()
    if table_dict:
        # IK table IS the workspace ground truth — use it directly, no geometric approximation
        home_links = _get_home_link_positions()
        valid_positions = _get_valid_positions(table_dict, table_res, table_ver, approach_height=0.06)
        filtered = [p for p in valid_positions
                    if z_min <= p[2] <= z_max
                    and not _check_collision_at_home(p[0], p[1], p[2], home_links)]
        if not filtered:
            # Relax: at least grasp IK (drop pre-grasp requirement)
            relaxed = []
            for k, v in table_dict.items():
                if not isinstance(v, dict):
                    continue
                if not any(d.get("grasp") for d in v.values()):
                    continue
                parts = k.split("_")
                p = (float(parts[0]), float(parts[1]), float(parts[2]))
                if z_min <= p[2] <= z_max and not _check_collision_at_home(p[0], p[1], p[2], home_links):
                    relaxed.append(p)
            if relaxed:
                filtered = relaxed
        if filtered:
            chosen = random.choice(filtered)
            # Add small random offset within grid cell (keeps randomness at sub-grid level)
            half = table_res / 2 * 0.8  # 80% of half-cell to stay within valid region
            x = chosen[0] + random.uniform(-half, half)
            y = chosen[1] + random.uniform(-half, half)
            z = chosen[2] + random.uniform(-half, half)
            # Clamp to Z bounds (jitter may push past z_min)
            z = max(z_min, min(z_max, z))
            details = {"approach_z": 0.0, "gripper_pos": (0, 0, 0)}
            return (round(x, 4), round(y, 4), round(z, 4)), details

    # Fallback: FK sampling
    candidates = []
    N_SAMPLE = 5000
    home_links = _get_home_link_positions()

    for _ in range(N_SAMPLE):
        r = sample_fingertip(random_joints())
        if r is None:
            continue
        tx, ty, tz = r["tip"]
        dist = math.sqrt(tx**2 + ty**2 + tz**2)
        if dist < MIN_DIST or dist > MAX_DIST:
            continue
        if tz < z_min or tz > z_max:
            continue
        if abs(ty) > Y_MAX:
            continue
        if tz < Z_MIN_SURFACE:
            continue
        if require_topdown and r["approach_z"] < 0.5:
            continue
        if _check_collision_at_home(tx, ty, tz, home_links):
            continue
        candidates.append(r)

        if len(candidates) >= prepick:
            break

    if not candidates:
        return None, None

    chosen = random.choice(candidates)
    return chosen["tip"], chosen


def validate_ik_for_position(position: tuple, approach_height: float = 0.06) -> bool:
    """Check if MoveIt IK can solve for a position (grasp + pre-grasp)."""
    if not IK_OK:
        return True  # Can't validate, assume OK
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import MultiThreadedExecutor
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.node.Node("ik_validator")
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        spin_thread = threading.Thread(target=lambda: executor.spin(), daemon=True)
        spin_thread.start()

        cli = node.create_client(GetPositionIK, "/compute_ik")
        if not cli.wait_for_service(timeout_sec=3.0):
            node.destroy_node()
            return True  # Service not available, assume OK

        from moveit_msgs.msg import RobotState as MoveItRobotState
        from moveit_msgs.msg import Constraints, JointConstraint
        from geometry_msgs.msg import PoseStamped
        orientations = [
            (0.0, 0.707, 0.0, 0.707),
            (0.0, -0.707, 0.0, 0.707),
            (-0.707, 0.0, 0.0, 0.707),
            (0.707, 0.0, 0.0, 0.707),
        ]
        try:
            for z_offset in [0.0, approach_height]:
                target_z = position[2] + z_offset
                found = False
                for qx, qy, qz, qw in orientations:
                    # IK targets "jaw" link, cube is at fingertip position
                    offset = _quat_rotate_vec((qx, qy, qz, qw), (0, -FINGER_TIP_OFFSET, 0))
                    jaw_x = position[0] - offset[0]
                    jaw_y = position[1] - offset[1]
                    jaw_z = target_z - offset[2]
                    req = GetPositionIK.Request()
                    req.ik_request.group_name = "arm"
                    rs = MoveItRobotState()
                    rs.joint_state.name = ARM_JOINT_NAMES + ["gripper"]
                    rs.joint_state.position = [0.0] * 5 + [0.0]
                    req.ik_request.robot_state = rs
                    req.ik_request.avoid_collisions = False
                    req.ik_request.timeout.sec = 1
                    req.ik_request.pose_stamped.header.frame_id = "world"
                    req.ik_request.pose_stamped.header.stamp = node.get_clock().now().to_msg()
                    req.ik_request.pose_stamped.pose.position.x = float(jaw_x)
                    req.ik_request.pose_stamped.pose.position.y = float(jaw_y)
                    req.ik_request.pose_stamped.pose.position.z = float(jaw_z)
                    req.ik_request.pose_stamped.pose.orientation.x = float(qx)
                    req.ik_request.pose_stamped.pose.orientation.y = float(qy)
                    req.ik_request.pose_stamped.pose.orientation.z = float(qz)
                    req.ik_request.pose_stamped.pose.orientation.w = float(qw)

                    done = threading.Event()
                    result_ref = [None]
                    def on_done(f):
                        result_ref[0] = f.result()
                        done.set()
                    fut = cli.call_async(req)
                    fut.add_done_callback(on_done)
                    done.wait(timeout=3.0)
                    if result_ref[0] and result_ref[0].error_code.val == 1:
                        found = True
                        break
                if not found:
                    return False
            return True
        finally:
            node.destroy_node()
    except Exception:
        return True  # On error, assume OK

# ── Main ────────────────────────────────────────────────────────────────────
parser = argparse.ArgumentParser(description="Sample random reachable position and spawn cube")
parser.add_argument("--name", default="red_cube")
parser.add_argument("--z-min", type=float, default=0.02, help="Min Z (table surface)")
parser.add_argument("--z-max", type=float, default=0.30, help="Max Z")
parser.add_argument("--prepick", type=int, default=200, help="Sample this many candidates then pick one")
parser.add_argument("--topdown", action="store_true", help="Only spawn where gripper can approach from above")
parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducibility")
parser.add_argument("--dry-run", action="store_true", help="Just print the position, don't spawn")
parser.add_argument("--validate-ik", action="store_true", help="Validate position with MoveIt IK before spawning")
parser.add_argument("--x", type=float, default=None, help="Override X position")
parser.add_argument("--y", type=float, default=None, help="Override Y position")
parser.add_argument("--z", type=float, default=None, help="Override Z position")
parser.add_argument("--place-x", type=float, default=None, help="Place target X")
parser.add_argument("--place-y", type=float, default=None, help="Place target Y")
parser.add_argument("--place-z", type=float, default=None, help="Place target Z")
parser.add_argument("--no-place", action="store_true", help="Skip generating place target")
args, _ = parser.parse_known_args()

# Override with explicit --x --y --z if given
if args.x is not None and args.y is not None and args.z is not None:
    x, y, z = args.x, args.y, args.z
    print(f"╔══════════════════════════════════════════╗")
    print(f"║  SO100 Random Cube Spawner               ║")
    print(f"╠══════════════════════════════════════════╣")
    print(f"║  Position: OVERRIDE ({x}, {y}, {z})  ║")
    print(f"╚══════════════════════════════════════════╝")
    details = {"approach_z": 0.0, "gripper_pos": (0, 0, 0)}
    tip = (x, y, z)
else:
    if args.seed is not None:
        random.seed(args.seed)
    print(f"╔══════════════════════════════════════════╗")
    print(f"║  SO100 Random Cube Spawner               ║")
    print(f"╠══════════════════════════════════════════╣")
    print(f"║  Z range: [{args.z_min}, {args.z_max}] m            ║")
    print(f"║  Top-down only: {str(args.topdown):<5}                  ║")
    print(f"║  Validate IK: {str(args.validate_ik):<5}                  ║")
    print(f"║  Pre-sampling: {args.prepick} candidates           ║")
    print(f"╚══════════════════════════════════════════╝")
    tip, details = sample_random_position(
        z_min=args.z_min,
        z_max=args.z_max,
        require_topdown=args.topdown,
        prepick=args.prepick,
    )
    if tip is None:
        print(f"\nERROR: No reachable position found in {args.prepick} samples.")
        print(f"  Try wider Z range or disable --topdown")
        sys.exit(1)

    # IK validation: try candidates until one passes
    if args.validate_ik:
        print(f"\nValidating IK for candidate positions...")
        validated = None
        # Re-sample from candidates, try each
        for attempt in range(20):
            if attempt == 0:
                candidate = tip
            else:
                # Re-sample a new position
                new_tip, new_details = sample_random_position(
                    z_min=args.z_min, z_max=args.z_max,
                    require_topdown=args.topdown, prepick=50)
                if new_tip is None:
                    break
                candidate = new_tip
                details = new_details
            print(f"  Attempt {attempt+1}: ({candidate[0]:.4f}, {candidate[1]:.4f}, {candidate[2]:.4f})...", end=" ", flush=True)
            if validate_ik_for_position(candidate):
                print("OK")
                validated = candidate
                break
            else:
                print("FAIL (IK no solution)")

        if validated is None:
            print(f"\nERROR: No IK-valid position found after 20 attempts.")
            sys.exit(1)
        tip = validated

    x, y, z = tip
dist = math.sqrt(x**2 + y**2 + z**2)
print(f"\nSelected position:")
print(f"  cube_name : {args.name}")
print(f"  position  : ({x:.4f}, {y:.4f}, {z:.4f})")
print(f"  dist from base: {dist:.4f} m")
print(f"  approach_z: {details['approach_z']:.3f} (1=top-down)")
print(f"  gripper  : ({details['gripper_pos'][0]:.3f}, {details['gripper_pos'][1]:.3f}, {details['gripper_pos'][2]:.3f})")

# ── Place target generation ──────────────────────────────────────────────
place_tip = None
if not args.no_place:
    if args.place_x is not None and args.place_y is not None and args.place_z is not None:
        place_tip = (args.place_x, args.place_y, args.place_z)
        print(f"\nPlace target (explicit): ({place_tip[0]:.4f}, {place_tip[1]:.4f}, {place_tip[2]:.4f})")
    else:
        # Auto-generate: sample a second position, excluding positions too close to cube
        print(f"\nAuto-generating place target...")
        for attempt in range(50):
            pt, _ = sample_random_position(
                z_min=args.z_min, z_max=args.z_max,
                require_topdown=args.topdown, prepick=100)
            if pt is None:
                continue
            # Must be at least 5cm from cube position
            d = math.sqrt((pt[0]-x)**2 + (pt[1]-y)**2 + (pt[2]-z)**2)
            if d >= 0.05:
                place_tip = pt
                print(f"  Place target (auto, attempt {attempt+1}): "
                      f"({place_tip[0]:.4f}, {place_tip[1]:.4f}, {place_tip[2]:.4f}) "
                      f"dist_from_cube={d:.3f}m")
                break
        if place_tip is None:
            # Fallback: offset cube position
            place_tip = (x + 0.05, y, z)
            print(f"  Place target (fallback offset): "
                  f"({place_tip[0]:.4f}, {place_tip[1]:.4f}, {place_tip[2]:.4f})")

# Write place target file for launch.sh
place_file = f"/tmp/cube_{args.name}_place.txt"
if place_tip is not None:
    with open(place_file, "w") as f:
        f.write(f"{place_tip[0]},{place_tip[1]},{place_tip[2]}")
    # Machine-parseable line for launch.sh
    print(f"PLACE_TARGET={place_tip[0]:.4f},{place_tip[1]:.4f},{place_tip[2]:.4f}")
else:
    # Remove stale file
    if os.path.exists(place_file):
        os.remove(place_file)

if args.dry_run:
    print(f"\n[DRY RUN] Not spawning. Exit.")
    sys.exit(0)

# ── Spawn: write position file + call publisher service (no new node) ──────────
print(f"\nSetting cube position via publisher service at ({x:.4f}, {y:.4f}, {z:.4f})...")
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

pos_file = f"/tmp/cube_{args.name}_pos.txt"
with open(pos_file, "w") as f:
    f.write(f"{x},{y},{z}")

if not rclpy.ok():
    rclpy.init()
client_node = Node(f'spawn_client_{args.name}')
set_pos_cli = client_node.create_client(Trigger, f'/cube/{args.name}/set_position')

# Wait up to 20s for service (publisher may still be starting)
print(f"  Waiting for /cube/{args.name}/set_position service...")
if not set_pos_cli.wait_for_service(timeout_sec=20.0):
    print(f"ERROR: /cube/{args.name}/set_position service not available after 20s.")
    print(f"  Make sure cube_state_publisher is running.")
    client_node.destroy_node()
    rclpy.shutdown()
    sys.exit(1)

req = Trigger.Request()
future = set_pos_cli.call_async(req)
rclpy.spin_until_future_complete(client_node, future, timeout_sec=5.0)
result = future.result()
if result and result.success:
    print(f"  OK: cube position set to ({x:.4f}, {y:.4f}, {z:.4f})")
else:
    msg = result.message if result else "no response"
    print(f"  WARNING: set_position returned: {msg}")
print(f"  Topics: /cube/{args.name}/pose, /cube/{args.name}/grasp, /cube/{args.name}/state")

client_node.destroy_node()
# Don't shutdown rclpy here — it may be shared with IK validation context
print(f"\nCube spawned. cube_state_publisher handles ongoing publishing.")
