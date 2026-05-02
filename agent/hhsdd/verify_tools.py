"""
专用校验工具 — 独立于 so100_tools，供 Agent 和 Dual-Auth 审计使用。

工具返回两部分：
- verified: bool  → 供审计系统做自动驳回（false = 自动注入失败反馈）
- details: dict  → 供 Agent 决策（距离、位置、状态等详细数据）
"""

import math
import time

# ── Tool Schema ──────────────────────────────────────────────────────────────

VERIFY_GRASP_TOOL = {
    "name": "verify_grasp",
    "description": (
        "Dedicated grasp verification. Computes actual EE-to-cube distance from "
        "joint states (FK) and cube topic. Returns verified:bool for audit + "
        "details for agent decision. Use after cube_grasp to confirm real grasp."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "cube_name": {
                "type": "string",
                "description": "Name of the cube to verify (default: red_cube)",
                "default": "red_cube",
            },
            "max_distance": {
                "type": "number",
                "description": "Max allowed EE-to-cube distance in meters (default: 0.01, must descend to cube)",
                "default": 0.01,
            },
        },
        "required": [],
    },
}

# ── Implementation ──────────────────────────────────────────────────────────

# Lazy imports to avoid circular deps
_sim = None
_cube_sub_cache = {}


def _get_sim():
    global _sim
    if _sim is None:
        from so100_tools import _get_sim as _gs
        _sim, _ = _gs()
    return _sim


def _get_cube_sub(cube_name: str):
    if cube_name not in _cube_sub_cache:
        from so100_tools import _get_cube_sub as _gcs
        _cube_sub_cache[cube_name] = _gcs(cube_name)
    return _cube_sub_cache[cube_name]


def verify_grasp(args: dict, budget: int = 0, agent_context: dict = None) -> dict:
    """Verify that the gripper is actually at the cube position.

    Uses forward kinematics (from /joint_states) to get the real EE position,
    then compares with the cube position from cube_state_publisher.

    Returns:
        verified: bool     — True if EE is within max_distance of cube
        details: dict      — distance, ee_pos, cube_pos, grasp_state, gripper_state
        output: str        — human-readable summary
    """
    t0 = time.time()
    cube_name = args.get("cube_name", "red_cube")
    max_distance = float(args.get("max_distance", 0.01))

    details = {
        "cube_name": cube_name,
        "verified": False,
        "distance": None,
        "ee_position": None,
        "cube_position": None,
        "grasp_state": "unknown",
        "gripper_value": None,
        "max_distance": max_distance,
    }

    # Get sim for gripper state only
    sim = _get_sim()

    # 1. Get cube state + EE position from cube_state_publisher (same source as cube_grasp)
    #    cube_publisher's grasp topic publishes [grasp_state, ee_x, ee_y, ee_z]
    #    where ee_* is the KDL FK result with EE_IK_OFFSET applied.
    #    This ensures consistency: verify_grasp and cube_grasp measure the same EE-cube distance.
    try:
        cube_sub = _get_cube_sub(cube_name)
        cd = cube_sub.get(timeout=0.5)
        cp = cd.get("pose")
        if cp and len(cp) == 3:
            details["cube_position"] = [round(v, 4) for v in cp]
        details["grasp_state"] = cd.get("state", "unknown")
        # Use cube_publisher's EE position (same data source as cube_grasp)
        grasp = cd.get("grasp")
        if grasp and len(grasp) >= 4:
            details["ee_position"] = [round(float(grasp[1]), 4),
                                      round(float(grasp[2]), 4),
                                      round(float(grasp[3]), 4)]
    except Exception as e:
        return {
            "success": True,
            "output": f"verify_grasp: 无法获取 cube 状态: {e}",
            "verified": False,
            "details": details,
        }

    # 2. Get gripper state (sim only, for diagnostic)
    try:
        cur = sim.get_current()
        details["gripper_value"] = round(cur.get("gripper", 0.0), 4)
    except Exception:
        pass

    # 3. Compute distance (using cube_publisher's EE position from grasp topic)
    if details["ee_position"] and details["cube_position"]:
        ex, ey, ez = details["ee_position"]
        cx, cy, cz = details["cube_position"]
        dist = math.sqrt((ex - cx)**2 + (ey - cy)**2 + (ez - cz)**2)
        details["distance"] = round(dist, 4)

    # 4. Verify: distance OK AND cube actually attached (state=grasped)
    #    Just being near the cube is NOT enough — must close gripper + cube_grasp to attach.
    dist_ok = details["distance"] is not None and details["distance"] <= max_distance
    state_ok = details["grasp_state"] == "grasped"
    details["verified"] = dist_ok and state_ok

    # 5. Build output
    verified = details["verified"]
    dist_str = f"{details['distance']:.4f}m" if details["distance"] is not None else "N/A"

    if verified:
        output = (
            f"✓ verify_grasp PASSED: EE-to-cube distance = {dist_str} ≤ {max_distance}m, cube attached\n"
            f"  EE: ({details['ee_position'][0]:.4f}, {details['ee_position'][1]:.4f}, {details['ee_position'][2]:.4f})\n"
            f"  Cube: ({details['cube_position'][0]:.4f}, {details['cube_position'][1]:.4f}, {details['cube_position'][2]:.4f})\n"
            f"  Gripper: {details['gripper_value']:.4f} rad | State: {details['grasp_state']}"
        )
    else:
        # Differentiate failure reasons
        if not dist_ok:
            reason = f"EE-to-cube distance = {dist_str} > {max_distance}m (not at cube)"
            hint = "Did you skip approach_distance=0.0? compute_ik → plan → execute to reach cube first."
        elif not state_ok:
            reason = f"cube state = '{details['grasp_state']}' (not 'grasped')"
            hint = ("You reached the cube but didn't grasp it. Required steps:\n"
                    f"  1. plan(joints={{...current..., gripper: -0.05}}) → execute → close gripper\n"
                    f"  2. cube_grasp → attach cube to gripper\n"
                    f"  3. Then retry verify_grasp")
        else:
            reason = "unknown"
            hint = ""
        output = (
            f"✗ verify_grasp FAILED → 0 points: {reason}\n"
            f"  EE: ({details['ee_position'][0]:.4f}, {details['ee_position'][1]:.4f}, {details['ee_position'][2]:.4f})\n"
            f"  Cube: ({details['cube_position'][0]:.4f}, {details['cube_position'][1]:.4f}, {details['cube_position'][2]:.4f})\n"
            f"  Gripper: {details['gripper_value']:.4f} rad | State: {details['grasp_state']}\n"
            f"  → {hint}"
        )

    return {
        "success": True,  # tool call succeeded
        "output": output,
        "verified": verified,     # for audit
        "details": details,       # for agent
    }
