#!/usr/bin/env python3
"""
Local KDL IK/FK solver for the SO100 arm.

Reuses chain building logic from spawn_random_cube.py.
Provides fast local IK solving (~1-5ms per call) without MoveIt/ROS service overhead.

Usage:
    from kdl_solver import KDLSolver
    solver = KDLSolver()
    ok, joints = solver.solve_ik((0.15, -0.03, 0.06), (0.707, 0, 0, 0.707))
    tip_pos, ee_frame = solver.forward(joints)
"""
import math
import os
import re

try:
    from urdf_parser_py.urdf import URDF
    import PyKDL
except ImportError:
    raise ImportError("PyKDL and urdf_parser_py required")

URDF_PATH = "/home/ros/lerobot/src/lerobot/skill/ros/install/so100_hardware/share/so100_hardware/config/so100_sim_visual_urdf.urdf"

JOINT_LIMITS = {
    "shoulder_pan":  (-2.0, 2.0),
    "shoulder_lift": (0.0, 1.8),
    "elbow_flex":    (-math.pi, math.pi),
    "wrist_flex":    (-2.5, 1.2),
    "wrist_roll":    (-math.pi, math.pi),
}

ARM_JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex",
                   "wrist_flex", "wrist_roll"]

FINGER_TIP_OFFSET = 0.08  # meters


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


def _quat_multiply(a, b):
    """Hamilton product of two quaternions (qx,qy,qz,qw)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    )


def rotation_from_to(src, dst):
    """Compute quaternion rotating unit vector src to unit vector dst.
    Returns (qx, qy, qz, qw)."""
    sx, sy, sz = src
    dx, dy, dz = dst
    dot = sx*dx + sy*dy + sz*dz
    if dot > 0.9999:
        return (0.0, 0.0, 0.0, 1.0)
    if dot < -0.9999:
        # 180° rotation — pick any perpendicular axis
        perp = (1.0, 0.0, 0.0) if abs(sx) < 0.9 else (0.0, 1.0, 0.0)
        cx = sy*perp[2] - sz*perp[1]
        cy = sz*perp[0] - sx*perp[2]
        cz = sx*perp[1] - sy*perp[0]
        ln = math.sqrt(cx*cx + cy*cy + cz*cz)
        if ln < 1e-10:
            return (0.0, 0.0, 0.0, 1.0)
        return (cx/ln, cy/ln, cz/ln, 0.0)
    # Cross product = rotation axis
    cx = sy*dz - sz*dy
    cy = sz*dx - sx*dz
    cz = sx*dy - sy*dx
    qw = math.sqrt((sx*sx+sy*sy+sz*sz)*(dx*dx+dy*dy+dz*dz)) + dot
    ln = math.sqrt(cx*cx + cy*cy + cz*cz + qw*qw)
    return (cx/ln, cy/ln, cz/ln, qw/ln)


def angle_axis_quat(angle, axis):
    """Quaternion for rotation by angle (radians) around axis (unit vector)."""
    half = angle * 0.5
    s = math.sin(half)
    return (axis[0]*s, axis[1]*s, axis[2]*s, math.cos(half))


def direction_to_quaternions(direction, n_twist=4):
    """Convert approach direction to list of gripper quaternions.

    The SO100 gripper tool axis is local -Y. We align -Y with the given
    direction, then enumerate twist rotations around that axis.

    Args:
        direction: (dx, dy, dz) unit vector — approach direction
                   (points FROM pre-grasp TO grasp, i.e. the direction
                   the gripper moves to reach the target)
        n_twist: number of twist angles (default 4: 0/90/180/270°)

    Returns:
        list of (qx, qy, qz, qw) — gripper orientations
    """
    d = direction
    ln = math.sqrt(d[0]**2 + d[1]**2 + d[2]**2)
    if ln < 1e-10:
        return [(0.707, 0.0, 0.0, 0.707)]  # fallback: top-down
    d = (d[0]/ln, d[1]/ln, d[2]/ln)

    # The gripper's tool direction is local -Y = (0, -1, 0)
    # We want R @ (0, -1, 0) = d  →  R @ (0, 1, 0) = -d
    # rotation_from_to maps src→dst, so src=(0,-1,0), dst=d
    base_q = rotation_from_to((0.0, -1.0, 0.0), d)

    quats = []
    for i in range(n_twist):
        twist_angle = 2.0 * math.pi * i / n_twist
        twist_q = angle_axis_quat(twist_angle, d)
        q = _quat_multiply(twist_q, base_q)
        quats.append(q)
    return quats


def fibonacci_sphere(n, hemisphere=True):
    """Generate n approximately uniform points on a sphere (or upper hemisphere).

    Uses Fibonacci spiral method. Returns list of (dx, dy, dz) unit vectors.
    If hemisphere=True, only returns points with z <= 0 (approaching from above
    or from the sides, not from below the workspace).
    """
    golden = (1.0 + math.sqrt(5.0)) / 2.0
    points = []
    for i in range(n):
        if hemisphere:
            # Sample z in [-1, 0]: approach from above/sides
            # Uniform distribution on lower hemisphere
            z = -((i + 0.5) / n)  # z from -0.5/n to -(n-0.5)/n ≈ -1
            z = max(-1.0, min(0.0, z))
            r = math.sqrt(max(0.0, 1.0 - z * z))
        else:
            z = 1.0 - 2.0 * (i + 0.5) / n
            r = math.sqrt(max(0.0, 1.0 - z * z))
        phi = 2.0 * math.pi * i / golden
        x = r * math.cos(phi)
        y = r * math.sin(phi)
        points.append((x, y, z))
    return points


def _load_urdf(urdf_path):
    """Load and clean URDF (remove ros2_control tags)."""
    with open(urdf_path) as f:
        urdf_str = f.read().lstrip()
    if urdf_str.startswith('<?xml'):
        end = urdf_str.find('?>') + 2
        urdf_str = urdf_str[end:].lstrip()
    urdf_str = re.sub(r'<ros2_control[^>]*>.*?</ros2_control>', '', urdf_str, flags=re.DOTALL)
    return URDF.from_xml_string(urdf_str)


def _build_kdl_chain(robot):
    """Build KDL chain: 5 arm joints + gripper joint (6-DOF chain to jaw link).

    Includes the gripper revolute joint so the IK solver can adjust it.
    This matches MoveIt's IK which solves for all 6 joints including gripper.
    """
    all_joints = list(ARM_JOINT_NAMES) + ["gripper"]
    chain = PyKDL.Chain()
    prev_child = None
    for jname in all_joints:
        j = robot.joint_map.get(jname)
        if j is None:
            continue
        if prev_child is not None and j.parent != prev_child:
            break
        kdl_joint_type = {
            'revolute': PyKDL.Joint.RotAxis,
            'prismatic': PyKDL.Joint.TransAxis,
        }.get(j.type, PyKDL.Joint.Fixed)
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


class KDLSolver:
    """Local KDL FK/IK solver for the SO100 arm."""

    def __init__(self, urdf_path=None):
        urdf_path = urdf_path or URDF_PATH
        self.robot = _load_urdf(urdf_path)
        self.chain = _build_kdl_chain(self.robot)
        self.n_joints = self.chain.getNrOfJoints()
        self.joint_names = list(ARM_JOINT_NAMES) + ["gripper"]

        # FK solver
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(self.chain)

        # Joint limits as JntArray (6 joints: 5 arm + gripper)
        all_limits = dict(JOINT_LIMITS)
        all_limits["gripper"] = (-0.05, 1.0)
        self.q_min = PyKDL.JntArray(self.n_joints)
        self.q_max = PyKDL.JntArray(self.n_joints)
        for i, jname in enumerate(self.joint_names):
            lo, hi = all_limits[jname]
            self.q_min[i] = lo
            self.q_max[i] = hi

        # IK solvers (Newton-Raphson with joint limits)
        self.ik_vel = PyKDL.ChainIkSolverVel_pinv(self.chain)
        self.ik_pos = PyKDL.ChainIkSolverPos_NR_JL(
            self.chain, self.q_min, self.q_max,
            self.fk_solver, self.ik_vel, maxiter=200, eps=1e-6)

    def forward(self, joints_dict):
        """Forward kinematics: joints_dict → (tip_position, ee_frame).

        tip_position is the fingertip (8cm offset along jaw local -Y).
        ee_frame is the jaw link frame.
        """
        kdl_j = PyKDL.JntArray(self.n_joints)
        for i, jname in enumerate(self.joint_names):
            kdl_j[i] = joints_dict.get(jname, 0.0)
        frame = PyKDL.Frame()
        if self.fk_solver.JntToCart(kdl_j, frame) != 0:
            return None, None
        tip = frame * PyKDL.Vector(0, -FINGER_TIP_OFFSET, 0)
        return (float(tip.x()), float(tip.y()), float(tip.z())), frame

    def solve_ik(self, target_position, orientation_quat, seed=None):
        """Solve IK for a target fingertip position + EE orientation.

        Args:
            target_position: (x, y, z) fingertip target in world frame
            orientation_quat: (qx, qy, qz, qw) EE orientation
            seed: dict of seed joint values, or None (zeros)

        Returns:
            (True, joints_dict) on success, (False, None) on failure.
        """
        # Compute jaw target from fingertip target
        qx, qy, qz, qw = orientation_quat
        offset = _quat_rotate_vec((qx, qy, qz, qw), (0, -FINGER_TIP_OFFSET, 0))
        jaw_x = target_position[0] - offset[0]
        jaw_y = target_position[1] - offset[1]
        jaw_z = target_position[2] - offset[2]

        # Build target frame
        rot = PyKDL.Rotation.Quaternion(qx, qy, qz, qw)
        target_frame = PyKDL.Frame(rot, PyKDL.Vector(jaw_x, jaw_y, jaw_z))

        # Seed (6 joints: 5 arm + gripper)
        q_init = PyKDL.JntArray(self.n_joints)
        if seed:
            for i, jname in enumerate(self.joint_names):
                q_init[i] = seed.get(jname, 0.0)

        # Solve
        q_out = PyKDL.JntArray(self.n_joints)
        ret = self.ik_pos.CartToJnt(q_init, target_frame, q_out)

        if ret == 0:
            joints = {ARM_JOINT_NAMES[i]: float(q_out[i]) for i in range(self.n_joints)}
            # Verify joint limits
            for jname, (lo, hi) in JOINT_LIMITS.items():
                val = joints.get(jname, 0.0)
                if val < lo - 0.01 or val > hi + 0.01:
                    return False, None
            return True, joints
        return False, None
