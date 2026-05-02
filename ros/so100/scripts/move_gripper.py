#!/usr/bin/env python3
"""
MoveIt-based gripper control via /move_action.

Uses MoveIt for gripper trajectory planning only (via /move_action with
goal_constraints), then executes the planned trajectory via the standalone
gripper_controller (bypassing so100_arm_controller to avoid race conditions).

Usage:
    ros2 run so100 so100_move_gripper --rad 0.524       # open ~30 degrees
    ros2 run so100 so100_move_gripper --rad 0.0          # near-closed
    ros2 run so100 so100_move_gripper --rad 0.524 --plan-only  # dry run
"""

import argparse
import sys
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.publisher import Publisher
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    Constraints,
    WorkspaceParameters,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    Constraints,
    AllowedCollisionMatrix,
    AllowedCollisionEntry,
)
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


ALL_LINKS = ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]
DISABLED_COLLISION_PAIRS = {
    ("base", "shoulder"), ("shoulder", "upper_arm"), ("upper_arm", "lower_arm"),
    ("lower_arm", "wrist"), ("wrist", "gripper"), ("gripper", "jaw"),
    ("wrist", "jaw"), ("base", "upper_arm"),
}


def build_acm() -> AllowedCollisionMatrix:
    acm = AllowedCollisionMatrix()
    acm.entry_names = ALL_LINKS
    n = len(ALL_LINKS)
    acm.entry_values = []
    for i in range(n):
        entry = AllowedCollisionEntry()
        entry.enabled = [False] * n
        acm.entry_values.append(entry)
    for a, b in DISABLED_COLLISION_PAIRS:
        if a in ALL_LINKS and b in ALL_LINKS:
            ia, ib = ALL_LINKS.index(a), ALL_LINKS.index(b)
            acm.entry_values[ia].enabled[ib] = True
            acm.entry_values[ib].enabled[ia] = True
    return acm


class MoveItGripper(Node):
    ARM_JOINTS = [
        "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll",
    ]
    GRIPPER_JOINT = "gripper"
    ALL_JOINTS = ARM_JOINTS + [GRIPPER_JOINT]

    def __init__(self):
        super().__init__("move_gripper")
        self.action_client = ActionClient(self, MoveGroup, "/move_action")
        # Publisher to so100_controller for the full 6-joint trajectory
        self.controller_pub: Publisher = self.create_publisher(
            JointTrajectory, "/so100_controller/joint_trajectory", qos_profile=10
        )
        self._latest: dict[str, float] = {}
        self._js_lock = threading.Lock()
        self._js_ready = threading.Event()

        self.js_sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, qos_profile=10
        )

        # Service client for setting up planning scene
        self.apply_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def _on_joint_state(self, msg: JointState):
        with self._js_lock:
            for name, pos in zip(msg.name, msg.position):
                if name in self.ALL_JOINTS:
                    self._latest[name] = float(pos)
        self._js_ready.set()

    def _apply_scene_state(self, positions: dict[str, float]) -> bool:
        """Set the planning scene robot state + ACM."""
        if not self.apply_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("apply_planning_scene service not available")
            return False

        req = ApplyPlanningScene.Request()
        req.scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        req.scene.robot_state.joint_state.name = list(positions.keys())
        req.scene.robot_state.joint_state.position = list(positions.values())
        req.scene.is_diff = False
        req.scene.allowed_collision_matrix = build_acm()

        fut = self.apply_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        result = fut.result()
        if result and result.success:
            self.get_logger().info("Planning scene state + ACM applied")
            return True
        self.get_logger().error(f"Failed to apply scene: {result}")
        return False

    def wait_for_joints(self, timeout: float = 5.0) -> bool:
        if not self._js_ready.wait(timeout=timeout):
            self.get_logger().error("Timeout waiting for /joint_states")
            return False
        with self._js_lock:
            present = set(self._latest.keys())
        missing = set(self.ALL_JOINTS) - present
        if missing:
            self.get_logger().error(f"Missing joints in state: {missing}")
            return False
        return True

    def get_current(self) -> dict[str, float]:
        with self._js_lock:
            return dict(self._latest)

    def _make_rs(self, positions: dict[str, float]) -> "RobotState":
        from moveit_msgs.msg import RobotState
        rs = RobotState()
        rs.joint_state.header.stamp = self.get_clock().now().to_msg()
        rs.joint_state.name = list(self.ALL_JOINTS)
        rs.joint_state.position = [positions.get(j, 0.0) for j in self.ALL_JOINTS]
        return rs

    def _plan_via_moveit(self, target_rad: float) -> tuple[bool, JointTrajectory | None]:
        """Plan gripper trajectory via MoveIt. Returns (success, trajectory)."""
        current = self.get_current()
        if not current:
            self.get_logger().error("No current state")
            return False, None

        if not self._apply_scene_state(current):
            return False, None
        self.get_logger().info(f"Current state for planning: {current}")
        req = MotionPlanRequest()
        req.planner_id = "RRTConnect"
        req.num_planning_attempts = 5
        req.allowed_planning_time = 3.0
        req.group_name = "arm"
        req.workspace_parameters.header.frame_id = "world"
        req.start_state = self._make_rs(current)

        # Only constrain the gripper — arm is FREE so the planner won't
        # command the arm through so100_arm_controller (which would race).
        constraints = Constraints()
        jc = JointConstraint()
        jc.joint_name = self.GRIPPER_JOINT
        jc.position = target_rad
        jc.tolerance_above = 0.5
        jc.tolerance_below = 0.5
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
        req.goal_constraints = [constraints]
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = True
        goal.planning_options.replan = False

        if not self.action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("/move_action server not available")
            return False, None

        self.get_logger().info(f"Planning gripper → {target_rad:.4f} rad")
        plan_ok = [False]
        result_traj = [None]
        done = threading.Event()

        def on_transition(fut):
            gh = fut.result()
            if not gh.accepted:
                self.get_logger().error("Goal rejected")
                done.set()
                return
            gh.get_result_async().add_done_callback(on_result)

        def on_result(fut):
            resp = fut.result()
            status = resp.status
            result = getattr(resp, "result", None)
            self.get_logger().info(f"Plan status={status}")
            if status == 4 and result is not None:
                jt = result.planned_trajectory.joint_trajectory
                if jt.points:
                    result_traj[0] = jt
                    plan_ok[0] = True
                    last = jt.points[-1]
                    jnames = jt.joint_names
                    gi = jnames.index(self.GRIPPER_JOINT) if self.GRIPPER_JOINT in jnames else -1
                    gp = last.positions[gi] if gi >= 0 else float("nan")
                    self.get_logger().info(
                        f"Plan OK: {len(jt.points)} points, final gripper={gp:.4f} rad"
                    )
                else:
                    ec = getattr(result.error_code, "val", "N/A")
                    self.get_logger().error(f"Plan empty (error_code={ec})")
            else:
                self.get_logger().error(f"Plan failed (status={status})")
            done.set()

        self.action_client.send_goal_async(goal).add_done_callback(on_transition)
        if not done.wait(timeout=15.0):
            self.get_logger().error("Plan timed out")
        return plan_ok[0], result_traj[0]

    def _execute_gripper_trajectory(self, joint_traj: "JointTrajectory") -> bool:
        """Build and send a 6-joint trajectory (arm hold, gripper move) to so100_controller."""
        # Get current arm positions to hold them steady
        current = self.get_current()
        if not current:
            self.get_logger().error("No current state available")
            return False

        gripper_idx = (
            joint_traj.joint_names.index(self.GRIPPER_JOINT)
            if self.GRIPPER_JOINT in joint_traj.joint_names
            else -1
        )
        if gripper_idx < 0:
            self.get_logger().error("Gripper joint not in planned trajectory!")
            return False

        # Extract gripper target from MoveIt plan
        last_pt = joint_traj.points[-1]
        gripper_target = last_pt.positions[gripper_idx]

        # Build full 6-joint trajectory: arm joints stay, gripper moves
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.header.frame_id = "world"
        traj.joint_names = self.ALL_JOINTS

        # Accumulate time: each point must be strictly after the previous
        accumulated_time = 0.0
        for pt in joint_traj.points:
            new_pt = JointTrajectoryPoint()
            # Arm joints: hold at current; gripper: follow planned path
            new_pt.positions = [
                current[j] for j in self.ARM_JOINTS
            ] + [pt.positions[gripper_idx]]
            if pt.velocities:
                new_pt.velocities = [0.0] * len(self.ARM_JOINTS) + [
                    pt.velocities[gripper_idx] * 0.5
                ]
            if pt.accelerations:
                new_pt.accelerations = [0.0] * len(self.ARM_JOINTS) + [
                    pt.accelerations[gripper_idx] * 0.5
                ]
            # Absolute time from trajectory start, with minimum 0.5s per point
            orig_time = (
                pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            )
            accumulated_time = max(accumulated_time + 0.5, orig_time)
            new_pt.time_from_start = Duration(
                sec=int(accumulated_time),
                nanosec=int((accumulated_time % 1) * 1e9),
            )
            traj.points.append(new_pt)

        self.get_logger().info(
            f"Executing 6-joint trajectory ({len(traj.points)} pts): "
            f"arm=[{', '.join(f'{current[j]:.3f}' for j in self.ARM_JOINTS)}], "
            f"gripper={traj.points[0].positions[-1]:.4f} → {gripper_target:.4f} rad"
        )
        self.controller_pub.publish(traj)
        return True

    def move_gripper(self, target_rad: float, plan_only: bool = False) -> bool:
        """Plan (and optionally execute) gripper movement via MoveIt."""
        ok, traj = self._plan_via_moveit(target_rad)
        if not ok:
            return False
        if plan_only:
            return True
        return self._execute_gripper_trajectory(traj)


def main():
    parser = argparse.ArgumentParser(description="MoveIt gripper control")
    parser.add_argument(
        "--rad", type=float, required=True,
        help="Target gripper angle in radians (URDF convention)",
    )
    parser.add_argument(
        "--plan-only", action="store_true",
        help="Only plan, do not execute",
    )
    args = parser.parse_args()

    rclpy.init()
    node = MoveItGripper()
    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    try:
        if not node.wait_for_joints(timeout=5.0):
            return 1
        success = node.move_gripper(args.rad, plan_only=args.plan_only)
        if not args.plan_only:
            # Wait for trajectory to execute
            node.get_logger().info("Waiting for trajectory to execute...")
            time.sleep(15)  # trajectory may take 10+s for 20 points at 0.5s each
        return 0 if success else 1
    finally:
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == "__main__":
    sys.exit(main())
