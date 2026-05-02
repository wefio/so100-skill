"""Unified robot configuration loader."""

import json
import math
from dataclasses import dataclass
from pathlib import Path


@dataclass
class RobotConfig:
    """Generic robot configuration."""
    model: str
    urdf_path: Path
    target_frame: str
    l1: float
    l2: float
    theta1_offset: float
    theta2_offset: float
    joint_limits: dict
    pid_params: dict
    collision_params: dict


class AnalyticIK:
    """Unified 2D planar IK solver."""

    def __init__(self, config: RobotConfig):
        self.config = config
        self.l1 = config.l1
        self.l2 = config.l2

    def solve(self, x: float, y: float) -> tuple[float, float] | None:
        """Solve IK for 2D planar arm."""
        r = math.sqrt(x**2 + y**2)
        r_max = self.l1 + self.l2

        if r > r_max or r < abs(self.l1 - self.l2):
            return None

        cos_theta2 = -(r**2 - self.l1**2 - self.l2**2) / (2 * self.l1 * self.l2)
        cos_theta2 = max(-1.0, min(1.0, cos_theta2))
        theta2 = math.pi - math.acos(cos_theta2)

        beta = math.atan2(y, x)
        gamma = math.atan2(self.l2 * math.sin(theta2), self.l1 + self.l2 * math.cos(theta2))
        theta1 = beta + gamma

        joint2 = theta1 + self.config.theta1_offset
        joint3 = theta2 + self.config.theta2_offset

        limits = self.config.joint_limits
        joint2 = max(limits["shoulder_lift"][0], min(limits["shoulder_lift"][1], joint2))
        joint3 = max(limits["elbow_flex"][0], min(limits["elbow_flex"][1], joint3))

        joint2_deg = 90 - math.degrees(joint2)
        joint3_deg = math.degrees(joint3) - 90

        return joint2_deg, joint3_deg


def load_robot_config(model: str) -> tuple[RobotConfig, type]:
    """Load robot config from JSON.

    Returns:
        (RobotConfig, AnalyticIK class)
    """
    config_path = Path(__file__).parent / model / "config.json"

    if not config_path.exists():
        raise FileNotFoundError(f"Config not found: {config_path}")

    with open(config_path) as f:
        data = json.load(f)

    kin = data["kinematics"]

    # Evaluate offset formulas
    theta1_offset = eval(kin["theta1_offset_formula"].replace("atan2", "math.atan2"))
    theta2_offset_formula = kin["theta2_offset_formula"].replace("atan2", "math.atan2")
    theta2_offset = eval(theta2_offset_formula, {"theta1_offset": theta1_offset, "math": math})

    urdf_path = Path(__file__).parent / model / data["urdf_path"]

    config = RobotConfig(
        model=model,
        urdf_path=urdf_path,
        target_frame=data.get("target_frame", "gripper_frame_link"),
        l1=kin["l1"],
        l2=kin["l2"],
        theta1_offset=theta1_offset,
        theta2_offset=theta2_offset,
        joint_limits=kin["joint_limits"],
        pid_params=data["pid"],
        collision_params=data["collision"],
    )

    return config, AnalyticIK
