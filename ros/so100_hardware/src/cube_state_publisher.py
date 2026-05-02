#!/usr/bin/env python3
"""
Cube State Publisher — publishes cube pose + grasp state independently.

Uses KDL (no lerobot dependency) for FK, runs in ROS Python environment.

Publishes to:
  /cube/{name}/pose   — PoseStamped (world frame)
  /cube/{name}/grasp  — Float32MultiArray [grasp_state, ee_x, ee_y, ee_z]
                        grasp_state: 0=resting, 1=grasped
  /cube/{name}/state  — String "grasped" or "resting"

Subscribes to:
  /joint_states       — robot joint states (from ros2_control)

EE position: matches sim_executor IK assumption.
  IK targets: jaw + R_jaw*(0,-0.08,0) = cube center.
  In gripper frame: (-0.0202, -0.0244) + (0, -0.08) = (-0.0202, -0.1044, 0).

Grasp detection (geometric):
  1. Line through jaws (with collision volume) intersects cube
  2. Jaw separation ≈ cube size (jaws touching cube, no penetration)
  3. Cube is within finger reach depth

Usage:
  ros2 run so100_hardware cube_state_publisher --name red_cube
  # Position is set later by spawn_random_cube.py via /cube/{name}/set_position service
"""

import argparse
import math
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState

try:
    from urdf_parser_py.urdf import URDF
    import PyKDL
    KDL_OK = True
except ImportError:
    KDL_OK = False

JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ROBOT_URDF_PATH = "/home/ros/lerobot/src/lerobot/skill/ros/install/so100_hardware/share/so100_hardware/config/so100_sim_visual_urdf.urdf"

# Gripper geometry in the gripper link frame (derived from URDF mesh analysis)
#   Approach direction: -Y (fingers extend along -Y, tips at Y≈-106mm)
#   Grip direction:    ±X (jaws close along X)
#   Rotation axis:      Z (gripper_joint rotates around Z)
MAX_JAW_OPENING = 0.024       # Max distance between jaw inner surfaces (m)
FINGER_TIP_Y = -0.08          # Grasp center Y offset from JAW frame (m)
# EE offset is now computed dynamically from jaw frame (FK includes gripper joint).
# JAW_ORIGIN_OFFSET kept for reference: URDF gripper_joint origin in gripper frame.
JAW_ORIGIN_OFFSET = (-0.0202, -0.0244, 0.0)
# Static EE_IK_OFFSET removed — fingertip in jaw frame is always (0, FINGER_TIP_Y, 0).
# FK now includes gripper joint, so the jaw frame rotates with the gripper.
GRIP_LINE_RADIUS = 0.002      # Collision volume radius of the grip line (m)
GRIP_TOLERANCE = 0.008        # Tolerance for jaw-cube contact (m)
JAW_DEPTH = 0.04              # Depth of the grip zone along approach (m)


def build_kdl_chain(urdf_str: str):
    """Build KDL chain from base to jaw (6 joints, including gripper).

    The chain ends at the JAW link (MoveIt arm group tip_link="jaw"),
    so FK returns the jaw frame including gripper rotation. Fingertip
    position is then jaw_frame + (0, FINGER_TIP_Y, 0) in jaw frame.
    """
    import re
    # Strip XML declaration and ros2_control (urdf_parser_py can't handle them)
    urdf_str = re.sub(r'<\?xml[^>]*\?>', '', urdf_str)
    urdf_str = re.sub(r'<ros2_control[^>]*>.*?</ros2_control>', '', urdf_str, flags=re.DOTALL)
    robot = URDF.from_xml_string(urdf_str)

    # Include gripper joint so FK gives jaw frame (MoveIt arm group tip_link="jaw").
    # The jaw frame includes gripper rotation, allowing accurate EE computation.
    ordered_joints = [
        "shoulder_pan", "shoulder_lift", "elbow_flex",
        "wrist_flex", "wrist_roll", "gripper"
    ]
    chain = PyKDL.Chain()
    prev_child = None
    for jname in ordered_joints:
        j = robot.joint_map.get(jname)
        if j is None:
            continue
        if prev_child is not None and j.parent != prev_child:
            break

        kdl_joint_type = {
            'revolute': PyKDL.Joint.RotAxis,
            'prismatic': PyKDL.Joint.TransAxis,
        }.get(j.type, PyKDL.Joint.Fixed)

        # Extract axis from URDF (axis is in child frame per URDF spec)
        axis_raw = j.axis
        if isinstance(axis_raw, (list, tuple)):
            ax_urdf = PyKDL.Vector(float(axis_raw[0]), float(axis_raw[1]), float(axis_raw[2]))
        elif hasattr(axis_raw, 'x'):
            ax_urdf = PyKDL.Vector(float(axis_raw.x), float(axis_raw.y), float(axis_raw.z))
        else:
            ax_urdf = PyKDL.Vector(0, 0, 1)

        # Extract URDF origin: xyz + rpy defines child link frame in parent frame
        o = j.origin
        origin_xyz = list(o.xyz) if o and hasattr(o, 'xyz') else [0.0, 0.0, 0.0]
        origin_rpy = list(o.rpy) if o and hasattr(o, 'rpy') else [0.0, 0.0, 0.0]

        # Build joint frame from URDF origin (T * R order: translate then rotate)
        frame_r = PyKDL.Frame(PyKDL.Rotation.RPY(
            float(origin_rpy[0]), float(origin_rpy[1]), float(origin_rpy[2])))
        frame_t = PyKDL.Frame(PyKDL.Vector(
            float(origin_xyz[0]), float(origin_xyz[1]), float(origin_xyz[2])))
        joint_frame = frame_t * frame_r

        # URDF axis is in child frame; rotate by joint_frame rotation to get parent frame
        ax_parent = joint_frame.M * ax_urdf
        kdl_joint = PyKDL.Joint(
            name=j.name,
            origin=joint_frame.p,
            axis=ax_parent,
            type=kdl_joint_type,
        )
        # Segment frame = URDF origin: rigid-body transform from joint to child link
        seg_frame = joint_frame  # same as frame_t * frame_r

        chain.addSegment(PyKDL.Segment(j.name, kdl_joint, seg_frame))
        prev_child = j.child
    return chain


class CubeStatePublisher(Node):
    def __init__(self, cube_name: str, position: tuple = None, size: float = 0.04,
                 grasp_distance: float = 0.06):
        super().__init__(f'cube_state_publisher_{cube_name}')
        self.cube_name = cube_name
        self.cube_size = size
        self.grasp_distance = grasp_distance
        self._position_set = position is not None
        self.cube_pos = list(position) if position is not None else [0.0, 0.0, 0.0]
        self._initial_pos = list(position) if position is not None else [0.0, 0.0, 0.0]
        self._grasp_state = "resting"
        self._attached = False
        self._latest_joints = {}
        self._lock = threading.Lock()

        # Publishers
        self.pose_pub = self.create_publisher(
            PoseStamped, f'/cube/{cube_name}/pose', qos_profile=10)
        self.grasp_pub = self.create_publisher(
            Float32MultiArray, f'/cube/{cube_name}/grasp', qos_profile=10)
        self.state_pub = self.create_publisher(
            String, f'/cube/{cube_name}/state', qos_profile=10)

        # Services — attach/release for sticky grasp
        self._attach_srv = self.create_service(
            Trigger, f'/cube/{cube_name}/attach', self._on_attach)
        self._release_srv = self.create_service(
            Trigger, f'/cube/{cube_name}/release', self._on_release)
        self._reset_srv = self.create_service(
            Trigger, f'/cube/{cube_name}/reset', self._on_reset)
        self._set_pos_srv = self.create_service(
            Trigger, f'/cube/{cube_name}/set_position', self._on_set_position)

        # Subscriber — /joint_states always available (sim: joint_state_broadcaster, hw: bridge)
        self.js_sub = self.create_subscription(
            JointState, '/joint_states', self._on_js, qos_profile=10)

        # FK solver
        self._fk_solver = None
        self._kdl_chain = None
        if KDL_OK:
            try:
                with open(ROBOT_URDF_PATH, 'r') as f:
                    urdf_str = f.read()
                # Strip XML declaration to avoid encoding issues with urdf_parser_py
                urdf_str = urdf_str.lstrip()
                if urdf_str.startswith('<?xml'):
                    end = urdf_str.find('?>') + 2
                    urdf_str = urdf_str[end:].lstrip()
                self._kdl_chain = build_kdl_chain(urdf_str)
                if self._kdl_chain and self._kdl_chain.getNrOfSegments() > 0:
                    self._fk_solver = PyKDL.ChainFkSolverPos_recursive(self._kdl_chain)
                    self.get_logger().info(
                        f"KDL FK ready: {self._kdl_chain.getNrOfSegments()} segments")
                else:
                    self.get_logger().warn("KDL chain empty, FK disabled")
            except Exception as e:
                self.get_logger().error(f"Failed to init KDL: {e}")
        else:
            self.get_logger().warn("PyKDL/urdf_parser_py not available, FK disabled")

        if self._position_set:
            self.get_logger().info(
                f"Cube '{cube_name}' pos={position}, size={size}m, "
                f"grasp_dist={grasp_distance}m")
        else:
            self.get_logger().warn(
                f"Cube '{cube_name}' NO position set — waiting for spawn_random_cube.py "
                f"to call /cube/{cube_name}/set_position")

    def _on_js(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                if name in JOINT_NAMES:
                    self._latest_joints[name] = float(pos)

    def _compute_jaw_frame(self, joints: dict):
        """Compute jaw link frame from KDL FK (6 joints, includes gripper). Returns PyKDL.Frame or None."""
        if self._fk_solver is None or self._kdl_chain is None:
            return None
        try:
            n = self._kdl_chain.getNrOfJoints()
            kdl_joints = PyKDL.JntArray(n)
            for i in range(n):
                seg = self._kdl_chain.getSegment(i)
                jnt_name = seg.getJoint().getName()
                jnt_type = seg.getJoint().getType()
                if jnt_type != PyKDL.Joint.Fixed and jnt_name in joints:
                    kdl_joints[i] = joints[jnt_name]
            pose = PyKDL.Frame()
            result = self._fk_solver.JntToCart(kdl_joints, pose)
            if result != 0:
                return None
            return pose
        except Exception as e:
            self.get_logger().warn(f"FK error: {e}", throttle_duration_sec=5.0)
            return None

    def _compute_ee_pose_kdl(self, joints: dict) -> dict:
        """Compute EE (fingertip) pose in world frame.

        FK gives jaw frame (6 joints including gripper). Fingertip is 8cm
        along jaw -Y axis. sim_executor IK uses GRIPPER_EE_OFFSET (5-DOF).
        in jaw frame — so jaw + R_jaw*(0,-0.08,0) = cube center.
        """
        jaw_frame = self._compute_jaw_frame(joints)
        if jaw_frame is None:
            return {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        ee = jaw_frame * PyKDL.Vector(0, FINGER_TIP_Y, 0)
        r, p_, y = jaw_frame.M.GetRPY()
        return {"x": float(ee.x()), "y": float(ee.y()), "z": float(ee.z()),
                "roll": r, "pitch": p_, "yaw": y}

    def _check_grasp_geometric(self, joints: dict) -> bool:
        """Geometric grasp detection (distance-first, axis sanity as refinement).

        1. EE finger-tip (jaw frame + (0,FINGER_TIP_Y,0)) to cube distance
        2. Jaw separation within bounds
        3. Cube not completely outside jaw height (Z-axis sanity)
        """
        import math as _math

        frame = self._compute_jaw_frame(joints)
        if frame is None:
            return False

        cube_world = PyKDL.Vector(*self.cube_pos)
        ee_tip = frame * PyKDL.Vector(0, FINGER_TIP_Y, 0)

        # ── Condition 1: Distance (primary) ──
        dist = _math.sqrt(
            (ee_tip.x() - cube_world.x()) ** 2
            + (ee_tip.y() - cube_world.y()) ** 2
            + (ee_tip.z() - cube_world.z()) ** 2
        )
        if dist > self.grasp_distance:
            return False

        # ── Condition 2: Jaw separation bounds ──
        gripper_val = joints.get("gripper", 0.0)
        jaw_sep = MAX_JAW_OPENING * max(0.0, 1.0 - gripper_val)

        # Upper bound: jaws must not be too wide to hold the cube
        if jaw_sep > self.cube_size * 1.8:
            return False

        # Lower bound: prevent exaggerated penetration through cube.
        # Allows minor overlap (e.g. gripper squeezing cube surface slightly)
        # but rejects jaws closing all the way through the cube.
        if jaw_sep < self.cube_size * 0.3:
            return False

        # ── Condition 3: Z-axis sanity (cube not above/below jaw height) ──
        z_ax = frame.M.UnitZ()
        along_z = PyKDL.dot(cube_world - frame.p, z_ax)
        if abs(along_z) > self.cube_size:
            return False

        return True

    def _on_attach(self, request, response):
        """Service handler: attach cube to gripper (sticky grasp)."""
        self._attached = True
        self.get_logger().info(f"Cube '{self.cube_name}' ATTACHED — will follow gripper")
        response.success = True
        response.message = f"attached at ({self.cube_pos[0]:.3f},{self.cube_pos[1]:.3f},{self.cube_pos[2]:.3f})"
        return response

    def _on_set_position(self, request, response):
        """Service handler: set cube world position (for spawn)."""
        # The Trigger service doesn't have position data, so we read from a
        # shared file written by spawn_random_cube.
        pos_file = f"/tmp/cube_{self.cube_name}_pos.txt"
        try:
            with open(pos_file) as f:
                x, y, z = [float(v) for v in f.read().strip().split(",")]
            self.cube_pos = [x, y, z]
            self._initial_pos = [x, y, z]
            self._attached = False
            self._grasp_state = "resting"
            self._position_set = True
            self.get_logger().info(
                f"Cube '{self.cube_name}' pos set to ({x:.4f},{y:.4f},{z:.4f})")
            response.success = True
            response.message = f"pos=({x:.4f},{y:.4f},{z:.4f})"
        except Exception as e:
            self.get_logger().warn(f"set_position failed: {e}")
            response.success = False
            response.message = str(e)
        return response

    def _on_reset(self, request, response):
        """Service handler: reset cube state (for respawn)."""
        self._attached = False
        self._grasp_state = "resting"
        # Reset to initial spawn position (stored in main())
        if hasattr(self, '_initial_pos'):
            self.cube_pos = list(self._initial_pos)
        self.get_logger().info(
            f"Cube '{self.cube_name}' state reset to resting, "
            f"pos=({self.cube_pos[0]:.3f},{self.cube_pos[1]:.3f},{self.cube_pos[2]:.3f})")
        response.success = True
        response.message = f"reset to ({self.cube_pos[0]:.3f},{self.cube_pos[1]:.3f},{self.cube_pos[2]:.3f})"
        return response

    def _on_release(self, request, response):
        """Service handler: release cube.

        When attached, cube_pos is updated every tick to the fingertip position.
        On release, we keep that position — no scene query needed (MoveIt
        GetPlanningScene returns zero poses for world objects).
        """
        self._attached = False
        self._needs_scene_query = False
        pos = list(self.cube_pos)
        self.get_logger().info(
            f"Cube '{self.cube_name}' RELEASED — pos stays at "
            f"({pos[0]:.3f},{pos[1]:.3f},{pos[2]:.3f})")
        response.success = True
        response.message = f"released at {pos[0]:.3f},{pos[1]:.3f},{pos[2]:.3f}"
        return response

    def _update_grasp(self, joints: dict):
        """Update grasp state using geometric check."""
        if self._check_grasp_geometric(joints):
            self._grasp_state = "grasped"
        else:
            self._grasp_state = "resting"

    def publish(self):
        with self._lock:
            joints = dict(self._latest_joints)

        stamp = self.get_clock().now().to_msg()

        # Not yet spawned — only publish "no_position" state
        if not self._position_set:
            self.state_pub.publish(String(data="no_position"))
            return

        ee_pose = self._compute_ee_pose_kdl(joints)
        self._update_grasp(joints)

        # Sticky grasp: when attached, cube follows finger tip
        if self._attached and ee_pose.get("x", 0) != 0:
            self.cube_pos = [ee_pose["x"], ee_pose["y"], ee_pose["z"]]

        # Pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = "world"
        pose_msg.pose.position.x = self.cube_pos[0]
        pose_msg.pose.position.y = self.cube_pos[1]
        pose_msg.pose.position.z = self.cube_pos[2]
        pose_msg.pose.orientation.w = 1.0
        self.pose_pub.publish(pose_msg)

        # Grasp
        state_val = 1.0 if self._grasp_state == "grasped" else 0.0
        grasp_msg = Float32MultiArray()
        grasp_msg.data = [state_val, ee_pose["x"], ee_pose["y"], ee_pose["z"]]
        self.grasp_pub.publish(grasp_msg)

        # State string
        self.state_pub.publish(String(data=self._grasp_state))

    def set_position(self, pos: tuple):
        self.cube_pos = list(pos)


def main():
    parser = argparse.ArgumentParser(description="Cube state publisher")
    parser.add_argument("--name", default="red_cube")
    parser.add_argument("--position", nargs=3, type=float, default=None,
                        help="Initial position x y z (default: wait for spawn_random_cube)")
    parser.add_argument("--size", type=float, default=0.04)
    parser.add_argument("--grasp-distance", type=float, default=0.06)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = CubeStatePublisher(args.name, args.position, args.size, args.grasp_distance)
    node.create_timer(0.1, node.publish)  # 10 Hz publish via timer
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
