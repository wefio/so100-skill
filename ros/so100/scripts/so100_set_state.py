#!/usr/bin/env python3
"""
Set initial robot state + ACM in MoveIt PlanningScene.
The ACM must be set before planning, otherwise collision checking
fails (ACM is normally loaded from SRDF but needs to be re-applied).
"""

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import RobotState, AllowedCollisionMatrix, AllowedCollisionEntry
from sensor_msgs.msg import JointState
import threading


ALL_LINKS = ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]

# Disabled collision pairs from SRDF
DISABLED_PAIRS = {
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
        entry.enabled = [False] * n  # collision checking ON by default
        acm.entry_values.append(entry)
    for a, b in DISABLED_PAIRS:
        if a in ALL_LINKS and b in ALL_LINKS:
            ia, ib = ALL_LINKS.index(a), ALL_LINKS.index(b)
            acm.entry_values[ia].enabled[ib] = True
            acm.entry_values[ib].enabled[ia] = True
    return acm


class StateSetter(Node):
    def __init__(self):
        super().__init__("so100_state_setter")
        self._joints: dict[str, float] = {}
        self._js_lock = threading.Lock()
        self._js_ready = threading.Event()

        self.js_sub = self.create_subscription(
            JointState, "/joint_states", self._on_joint_state, qos_profile=10
        )

        self.get_logger().info("Waiting for GetPlanningScene service...")
        self.client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.client.wait_for_service(timeout_sec=10.0)

        if not self._js_ready.wait(timeout=5.0):
            self.get_logger().warn("Timeout waiting for /joint_states — proceeding anyway")

        with self._js_lock:
            names = list(self._joints.keys())
            positions = [self._joints[k] for k in names]

        self.get_logger().info(f"Applying state: {dict(zip(names, positions))}")

        req = ApplyPlanningScene.Request()
        req.scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        req.scene.robot_state.joint_state.name = names
        req.scene.robot_state.joint_state.position = positions
        req.scene.is_diff = False

        # Also set the ACM so collision checking works
        req.scene.allowed_collision_matrix = build_acm()

        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if future.result() and future.result().success:
            self.get_logger().info("Successfully set robot state + ACM!")
        else:
            self.get_logger().error(f"Failed to set state: {future.result()}")

    def _on_joint_state(self, msg: JointState):
        with self._js_lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = float(pos)
        self._js_ready.set()


def main():
    rclpy.init()
    node = StateSetter()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
