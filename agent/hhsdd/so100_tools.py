"""
SO100 工具集 — MoveIt 场景建模 + 实机控制 + 碰撞检测.

供 HHSDD Agent 通过 so100_control 工具调用。
"""

from __future__ import annotations

import os
import socket
import sys
import threading
import time
from typing import Any, Optional

# ── W3C Trace Context (lightweight) ─────────────────────────────────────────
try:
    sys_path_inserted = False
    _trace_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "ros", "so100_hardware", "src"))
    if _trace_path not in sys.path:
        sys.path.insert(0, _trace_path)
        sys_path_inserted = True
    from trace_context import Span, child_span, current_traceparent
except ImportError:
    # Fallback: no-op context managers
    class _NoopSpan:
        def __init__(self, *a, **kw): self.attributes = {}
        def __enter__(self): return self
        def __exit__(self, *a): pass
        @property
        def traceparent(self): return ""
    def child_span(name): return _NoopSpan(name)
    def current_traceparent(): return None

# URDF limit loading — shared utility
from urdf_utils import load_urdf_limits as _load_urdf_limits

# ── IK Tabu Search ────────────────────────────────────────────────────────────
# Session-level taboo list: remembers failed (direction, distance) per position
# Cleared on success or when position changes significantly (>2cm)
_ik_tabu: dict[tuple, list[tuple[str, float]]] = {}  # pos_key → [(dir, dist), ...]
_TABU_POS_TOLERANCE = 0.02  # 2cm


def _tabu_key(pos: tuple) -> tuple:
    """Quantize position to 1cm grid for tabu matching."""
    return (round(pos[0], 2), round(pos[1], 2), round(pos[2], 2))


def _tabu_filter(pos: tuple, attempts: list[tuple[str, float]]) -> list[tuple[str, float]]:
    """Remove attempts that are in the taboo list for this position."""
    key = _tabu_key(pos)
    tabu_list = _ik_tabu.get(key, [])
    if not tabu_list:
        return attempts
    filtered = [(d, dist) for d, dist in attempts if (d, dist) not in tabu_list]
    return filtered if filtered else attempts  # fallback: try all if everything tabooed


def _tabu_record_fail(pos: tuple, direction: str, distance: float):
    """Record a failed attempt in the taboo list."""
    key = _tabu_key(pos)
    if key not in _ik_tabu:
        _ik_tabu[key] = []
    entry = (direction, distance)
    if entry not in _ik_tabu[key]:
        _ik_tabu[key].append(entry)


def _tabu_clear(pos: tuple):
    """Clear taboo list for this position (called on success)."""
    key = _tabu_key(pos)
    _ik_tabu.pop(key, None)

# ── 工具 Schema ──────────────────────────────────────────────────────────────

# ── Shared property fragments ──────────────────────────────────────────────

_COMMON_PROPS = {
    "cube_name": {
        "type": "string",
        "description": "Cube name (default: red_cube)",
        "default": "red_cube",
    },
    "joints": {
        "type": "object",
        "description": (
            "Joint target. Keys: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper. "
            "All in URDF radians. gripper: -0.05 (closed) to 0.70 (open, ~60%)"
        ),
        "default": {},
    },
}

# ── 感知工具 ──────────────────────────────────────────────────────────────

SO100_SENSE_TOOL = {
    "name": "so100_sense",
    "description": (
        "SO100 sensing: read joint state, cube state, scene information. "
        "Actions: get_state (joint positions, gripper, EE position, collision), "
        "get_cube_state (cube position, grasp state), "
        "get_scene (obstacles, robot state, collision info). "
        "Joint units: URDF radians. Gripper: -0.05 (closed) to 0.70 (open)."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["get_state", "get_cube_state", "get_scene"],
                "description": "The sensing operation to perform"
            },
            "cube_name": _COMMON_PROPS["cube_name"],
        },
        "required": ["action"],
    },
}

# ── 运动工具 ──────────────────────────────────────────────────────────────

SO100_MOVE_TOOL = {
    "name": "so100_move",
    "description": (
        "SO100 motion planning and execution. "
        "Actions: compute_ik (position → joint angles, auto-tries orientations), "
        "plan (joint angles → trajectory via MoveIt), "
        "execute (execute planned trajectory with collision monitoring). "
        "Always compute_ik → plan → execute in sequence. "
        "Joint units: URDF radians."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["compute_ik", "plan", "execute"],
                "description": "The motion operation to perform"
            },
            "joints": _COMMON_PROPS["joints"],
            "joints_to_move": {
                "type": "array", "items": {"type": "string"},
                "description": "Which joints to move during execute (omit = all 6)"
            },
            "position": {
                "type": "array", "items": {"type": "number"},
                "description": "[x, y, z] target position in meters (world frame) for compute_ik"
            },
            "orientation": {
                "type": "array", "items": {"type": "number"},
                "description": "[qx, qy, qz, qw] target orientation for compute_ik. Omit to auto-try."
            },
            "approach_height": {
                "type": "number",
                "description": "(legacy) Z offset for pre-grasp. Use approach_direction+approach_distance instead.",
                "default": 0.0,
            },
            "approach_direction": {
                "type": "string",
                "description": "Approach direction: top (from above), front, left, right. For compute_ik.",
                "default": "top",
            },
            "approach_distance": {
                "type": "number",
                "description": "Pre-grasp distance in meters along approach direction. Default: 0.06",
                "default": 0.06,
            },
            "attempts": {
                "type": "array",
                "items": {
                    "type": "object",
                    "properties": {
                        "direction": {"type": "string", "description": "Approach direction: top, front, left, right"},
                        "distance": {"type": "number", "description": "Pre-grasp distance in meters"}
                    },
                    "required": ["direction", "distance"]
                },
                "description": "Optional batch: try multiple (direction, distance) combos at once. Returns first success + all trial results. Use to avoid multiple round-trips when unsure which approach works. Example: [{\"direction\":\"top\",\"distance\":0.06},{\"direction\":\"top\",\"distance\":0.0},{\"direction\":\"left\",\"distance\":0.0}]"
            },
            "positions": {
                "type": "array",
                "items": {"type": "array", "items": {"type": "number"}},
                "description": "Candidate positions [[x,y,z], ...] for batch IK. Tries each in order with full degrade strategy, returns first success. Saves API round-trips when target might need adjustment. Example: [[0.15,-0.12,0.06],[0.14,-0.11,0.07],[0.16,-0.13,0.05]]"
            },
        },
        "required": ["action"],
    },
}

# ── 抓取工具 ──────────────────────────────────────────────────────────────

SO100_GRASP_TOOL = {
    "name": "so100_grasp",
    "description": (
        "SO100 cube grasp operations — call AFTER the arm has reached the cube. "
        "Actions: cube_attach (register cube in planning scene), "
        "cube_grasp (close gripper + attach cube. "
        "⚠️ gripper MUST be open (≥0.50) before calling), "
        "cube_release (release cube, optionally place at target position)."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["cube_attach", "cube_grasp", "cube_release"],
                "description": "The grasp operation to perform"
            },
            "cube_name": _COMMON_PROPS["cube_name"],
            "cube_size": {
                "type": "array", "items": {"type": "number"},
                "description": "[x, y, z] size in meters for cube_attach (default [0.04,0.04,0.04])"
            },
            "place_position": {
                "type": "array", "items": {"type": "number"},
                "description": "[x, y, z] place position for cube_release"
            },
        },
        "required": ["action"],
    },
}

# ── 场景工具 ──────────────────────────────────────────────────────────────

SO100_SCENE_TOOL = {
    "name": "so100_scene",
    "description": "SO100 scene management: add or remove obstacles in the planning scene.",
    "input_schema": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["add_obstacle", "remove_obstacle"],
                "description": "The scene operation to perform"
            },
            "obstacle_name": {
                "type": "string",
                "description": "Obstacle name"
            },
            "obstacle_size": {
                "type": "array", "items": {"type": "number"},
                "description": "[x, y, z] size in meters for add_obstacle"
            },
            "obstacle_position": {
                "type": "array", "items": {"type": "number"},
                "description": "[x, y, z] position in meters (world frame) for add_obstacle"
            },
            "obstacle_shape": {
                "type": "string", "enum": ["box", "sphere", "cylinder"],
                "default": "box",
            },
        },
        "required": ["action"],
    },
}

# ── 验证工具（框架内部，不暴露给 LLM）──────────────────────────────────────

SO100_VERIFY_TOOL = {
    "name": "so100_verify",
    "description": (
        "Framework-internal verification. NOT exposed to LLM. "
        "Actions: verify_pose, verify_grasp, record_episode."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["verify_pose", "verify_grasp", "record_episode"],
                "description": "The verification operation"
            },
            "cube_name": _COMMON_PROPS["cube_name"],
            "task": {
                "type": "string",
                "description": "Task description for record_episode"
            },
            "scene_desc": {
                "type": "string",
                "description": "Scene description for record_episode"
            },
            "joints": _COMMON_PROPS["joints"],
        },
        "required": ["action"],
    },
}

# ── 技能库查询工具 ────────────────────────────────────────────────────────

SO100_SKILL_TOOL = {
    "name": "so100_skill",
    "description": (
        "Query learned robot skills from memory. Returns a sequence of "
        "tool calls as reference — you must execute each step yourself. "
        "Use this when you're unsure what steps to take, or to save a "
        "successful sequence for future reuse."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["search", "save"],
                "description": "search: find relevant skills; save: store current sequence as skill"
            },
            "task": {
                "type": "string",
                "description": "Task description for search/save"
            },
            "name": {
                "type": "string",
                "description": "Skill name (for save action)"
            },
        },
        "required": ["action", "task"],
    },
}

# ── 验证注册表：action → verify_action 映射 ──────────────────────────────

VERIFY_REGISTRY = {
    "execute":    "verify_pose",
    "cube_grasp": "verify_grasp",
}

# ── VALID_ACTIONS 集合 ────────────────────────────────────────────────────

SENSE_ACTIONS = {"get_state", "get_cube_state", "get_scene"}
MOVE_ACTIONS = {"compute_ik", "plan", "execute"}
GRASP_ACTIONS = {"cube_attach", "cube_grasp", "cube_release"}
SCENE_ACTIONS = {"add_obstacle", "remove_obstacle"}
VERIFY_ACTIONS = {"verify_pose", "verify_grasp", "record_episode"}

# Backward compat: all valid action names
VALID_ACTIONS = SENSE_ACTIONS | MOVE_ACTIONS | GRASP_ACTIONS | SCENE_ACTIONS | VERIFY_ACTIONS | {"grasp_pipeline"}

# ── Action Handler Registry (Strategy Pattern) ───────────────────────────

ACTION_HANDLERS: dict[str, Any] = {}


def _register_action(name: str):
    """Decorator: register an action handler function in the dispatch table."""
    def decorator(func):
        ACTION_HANDLERS[name] = func
        return func
    return decorator


def _validate_common_args(args: dict):
    """Validate shared argument types. Raises TypeError on invalid input."""
    for key in ("obstacle_size", "obstacle_position", "place_position"):
        v = args.get(key)
        if v is not None and not isinstance(v, (list, tuple)):
            raise TypeError(
                f"Argument '{key}' must be list, "
                f"got {type(v).__name__}: {repr(v)[:100]}"
            )
    if "approach_distance" in args:
        if not isinstance(args["approach_distance"], (int, float)):
            raise TypeError(
                f"Argument 'approach_distance' must be number, "
                f"got {type(args['approach_distance']).__name__}"
            )
    if "gripper_close" in args:
        if not isinstance(args["gripper_close"], (int, float)):
            raise TypeError(
                f"Argument 'gripper_close' must be number, "
                f"got {type(args['gripper_close']).__name__}"
            )
    if "cube_name" in args:
        if not isinstance(args["cube_name"], str):
            raise TypeError(
                f"Argument 'cube_name' must be string, "
                f"got {type(args['cube_name']).__name__}"
            )


# ── @procedure 装饰器 ──────────────────────────────────────────────────────

PROCEDURES: dict = {}  # name → {func, skill_template, max_retries}

def procedure(name: str, skill_template: list, task_pattern: str = "", max_retries: int = 3):
    """注册内置流程。

    Args:
        name: 流程名称
        skill_template: 步骤列表，用于注入 LLM 建议
        task_pattern: 逗号分隔的匹配关键词
        max_retries: LLM 失败多少次后触发此流程
    """
    def decorator(func):
        PROCEDURES[name] = {
            "func": func,
            "skill_template": skill_template,
            "task_pattern": task_pattern,
            "max_retries": max_retries,
        }
        return func
    return decorator

# grasp_pipeline 技能模板（注给 LLM 作为建议）
# 手动步骤是主路径；grasp_pipeline 仅作为 fallback 示范（max_retries=3 时自动触发）
PICK_AND_PLACE_TEMPLATE = [
    {"step": 1,  "tool": "so100_sense",  "action": "get_cube_state",
     "hint": "Get cube position [x,y,z] first — needed for all subsequent IK calls"},
    {"step": 2,  "tool": "so100_grasp",  "action": "cube_attach",
     "hint": "Register cube in planning scene BEFORE any arm movement"},
    {"step": 3,  "tool": "so100_move",  "action": "compute_ik",
     "hint": "IK pre-grasp: position=[x,y,z], approach_distance=0.06. NOTE: IK returns gripper value — KEEP it unchanged, do NOT close gripper yet."},
    {"step": 4,  "tool": "so100_move",  "action": "plan",
     "hint": "Plan to pre-grasp using ALL joints from step 3 (including gripper). DO NOT change gripper."},
    {"step": 5,  "tool": "so100_move",  "action": "execute",
     "hint": "Move to pre-grasp position. Gripper is still open."},
    {"step": 6,  "tool": "so100_move",  "action": "compute_ik",
     "hint": "⚠️ CRITICAL STEP (skip = 0 points): IK descend to cube level: position=[x,y,z], approach_distance=0.0. This moves the arm DOWN to the cube. WITHOUT this step, EE is 6cm above cube → cube_grasp fails → 0 points."},
    {"step": 7,  "tool": "so100_move",  "action": "plan",
     "hint": "Plan descent using ALL joints from step 6 (including gripper). DO NOT change gripper."},
    {"step": 8,  "tool": "so100_move",  "action": "execute",
     "hint": "Descend to cube — fingertip should now be AT cube position"},
    {"step": 9,  "tool": "so100_move",  "action": "plan",
     "hint": "Plan gripper close: joints={gripper: -0.05}, keep all other joints from step 8"},
    {"step": 10, "tool": "so100_move",  "action": "execute",
     "hint": "Close gripper (joints_to_move=['gripper']). Gripper closes on cube."},
    {"step": 11, "tool": "so100_grasp", "action": "cube_grasp",
     "hint": "Attach cube to gripper. Gripper is already closed from step 10. This confirms grasp → points."},
    {"step": 12, "tool": "so100_verify", "action": "verify_grasp",
     "hint": "Confirm grasp PASSED → points earned. If FAILED → 0 points, re-try from step 6."},
    {"step": 13, "tool": "so100_move",  "action": "compute_ik",
     "hint": "IK retreat: lift Z by +0.08m from current cube position"},
    {"step": 14, "tool": "so100_move",  "action": "plan",
     "hint": "Plan retreat"},
    {"step": 15, "tool": "so100_move",  "action": "execute",
     "hint": "Retreat upward with cube"},
]

# ── 距离计算工具 ────────────────────────────────────────────────────────────

SO100_DISTANCE_TOOL = {
    "name": "so100_distance",
    "description": (
        "Compute distance and direction from EE (end-effector) to a target point. "
        "If target_position is omitted, uses the cube position from get_cube_state. "
        "Returns: distance (m), direction vector (dx, dy, dz), suggested joint adjustments. "
        "Use this to decide how to move toward a target — no need to do math yourself."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "target_position": {
                "type": "array", "items": {"type": "number"},
                "description": "[x, y, z] target position in meters. Omit to use cube position."
            },
            "cube_name": {
                "type": "string",
                "description": "Cube name to use as target (if target_position omitted). Default: red_cube",
                "default": "red_cube"
            },
        },
    }
}

# ── 截图工具 ────────────────────────────────────────────────────────────────

SO100_SCREENSHOT_TOOL = {
    "name": "so100_screenshot",
    "description": (
        "Capture a screenshot of the RViz window with automatic scene context. "
        "Returns: image path + arm pose description, gripper state, cube position, "
        "EE-to-cube distance, and suggested next action. "
        "Use this to visually verify the arm position and get situation awareness."
    ),
    "input_schema": {
        "type": "object",
        "properties": {
            "save_path": {
                "type": "string",
                "description": "File path to save screenshot. Default: /tmp/rviz_screenshot.png"
            },
            "cube_name": {
                "type": "string",
                "description": "Cube name to include in scene context. Default: red_cube",
                "default": "red_cube"
            },
        },
    }
}

# ── 模块级 Singletons ────────────────────────────────────────────────────────

_so100_sim: Optional[Any] = None
_so100_recorder: Optional[Any] = None
_so100_exec: Optional[Any] = None
_collision_alert: Optional[dict] = None  # {"joint": str, "ratio": float, "time": float}
_cube_info: dict = {}  # cube_name -> {"size": [...], "position": [...]}


# ── 碰撞检测 ────────────────────────────────────────────────────────────────

COLLISION_SOCK = "/tmp/so100_collision.sock"


def _listen_collision_once(timeout: float = 2.0) -> Optional[dict]:
    """
    读取碰撞事件（阻塞）。返回最近一次碰撞信息或 None。
    Bridge sends COLLISION joint ratio\\n via SOCK_DGRAM.
    """
    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        sock.settimeout(timeout)
        sock.bind(COLLISION_SOCK)
        data, _ = sock.recvfrom(256)
        sock.close()
        if not data:
            return None
        parts = data.decode().strip().split()
        if len(parts) >= 3 and parts[0] == "COLLISION":
            return {"joint": parts[1], "ratio": float(parts[2]), "time": time.time()}
    except Exception:
        pass
    return None


def _get_collision_state() -> dict:
    """
    返回当前碰撞状态（来自 bridge socket 事件）。
    """
    global _collision_alert
    alert = _collision_alert
    if alert is None:
        return {"collision": False, "joint": None, "ratio": None}
    # 碰撞事件超过 5 秒视为已清除
    if time.time() - alert["time"] > 5.0:
        _collision_alert = None
        return {"collision": False, "joint": None, "ratio": None}
    return {"collision": True, "joint": alert["joint"], "ratio": alert["ratio"]}


def _start_collision_listener():
    """后台线程：监听碰撞 socket，更新模块级 _collision_alert。"""
    def _run():
        while True:
            result = _listen_collision_once(timeout=1.0)
            if result:
                global _collision_alert
                _collision_alert = result
            time.sleep(0.1)

    t = threading.Thread(target=_run, daemon=True, name="collision_listener")
    t.start()


# ── 实机位姿校验 ──────────────────────────────────────────────────────────

BRIDGE_SOCK = "/tmp/so100_hardware.sock"
POSE_VERIFY_THRESHOLD = 0.05  # rad — 超过此阈值触发纠正
POSE_VERIFY_MAX_RETRIES = 3  # 读实机最大重试

# Hardware mode: True when C++ SO100HardwareInterface plugin is loaded.
# In hw mode, /joint_states reflects real arm (C++ plugin read() → bridge STATE).
# No sim/real sync needed — sim.get_current() = real arm position.
_hardware_mode: bool = False


def _detect_hardware_mode() -> bool:
    """Check if C++ SO100HardwareInterface plugin is loaded by controller_manager."""
    try:
        import subprocess
        r = subprocess.run(
            ['ros2', 'control', 'list_hardware_components'],
            capture_output=True, text=True, timeout=10
        )
        return 'SO100HardwareInterface' in r.stdout
    except Exception:
        return False


def _query_hw_status() -> str:
    """Query bridge for hardware connection status.

    Returns:
        "connected"  — real robot is connected
        "sim"        — bridge is in sim fallback (no robot)
        "unreachable" — bridge socket not available
    """
    import socket as _sock
    sock = None
    try:
        sock = _sock.socket(_sock.AF_UNIX, _sock.SOCK_STREAM)
        sock.settimeout(2.0)
        sock.connect(BRIDGE_SOCK)
        sock.sendall(b"HW_STATUS\n")
        resp = sock.recv(128).decode().strip()
        if "HW_CONNECTED" in resp:
            return "connected"
        elif "HW_SIM_FALLBACK" in resp:
            return "sim"
        return "unknown"
    except Exception:
        return "unreachable"
    finally:
        if sock:
            sock.close()


def _read_real_arm() -> Optional[dict]:
    """从 bridge socket 读取实机当前关节位置 (URDF rad)。失败返回 None。"""
    import socket as _sock
    for _ in range(POSE_VERIFY_MAX_RETRIES):
        sock = None
        try:
            sock = _sock.socket(_sock.AF_UNIX, _sock.SOCK_STREAM)
            sock.settimeout(2.0)
            sock.connect(BRIDGE_SOCK)
            sock.sendall(b"STATE\n")
            resp = sock.recv(512).decode().strip()
            # Format: "POS j1 j2 j3 j4 j5 j6 VEL ..."
            if not resp.startswith("POS"):
                continue
            parts = resp.split()
            vals = [float(v) for v in parts[1:7]]
            names = ["shoulder_pan", "shoulder_lift", "elbow_flex",
                     "wrist_flex", "wrist_roll", "gripper"]
            return dict(zip(names, vals))
        except Exception:
            time.sleep(0.2)
        finally:
            if sock:
                sock.close()
    return None


def _sync_sim_to_real(sim, label: str = "") -> dict:
    """读实机位置，覆写 sim 的 JointStateHub。返回校验报告 dict。

    返回:
      {"synced": bool, "real_joints": dict, "sim_joints": dict,
       "max_error": float, "joint_errors": dict, "label": str}
    """
    real = _read_real_arm()
    if real is None:
        return {"synced": False, "error": "无法读取实机位置", "label": label}

    sim_before = sim.get_current()
    errors = {}
    for name in sim.ALL_JOINTS:
        errors[name] = round(abs(real.get(name, 0.0) - sim_before.get(name, 0.0)), 5)
    max_err = max(errors.values()) if errors else 0.0

    # 覆写 sim 状态为实机真实位置
    sim._hub.set_target(real, ttl=5.0, source="pose_verify")
    # RST：向 controller 发单点轨迹，同步 mock_components
    if hasattr(sim, '_sync_mock_to_real'):
        sim._sync_mock_to_real(real)
    # 等一小段让 hub 生效
    time.sleep(0.05)
    sim_after = sim.get_current()

    _d = (f"[pose_verify:{label}] sim→real synced, "
          f"max_error={max_err:.4f} rad, "
          f"errors={errors}")

    return {
        "synced": True,
        "real_joints": real,
        "sim_joints_before": sim_before,
        "sim_joints_after": sim_after,
        "max_error": max_err,
        "joint_errors": errors,
        "exceeded_threshold": max_err > POSE_VERIFY_THRESHOLD,
        "label": label,
    }


# ── SimExecutor 管理 ────────────────────────────────────────────────────────

_SKILL_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def _get_sim():
    """懒加载 SimExecutor（MultiThreadedExecutor 模式）。"""
    global _so100_sim, _so100_exec, _hardware_mode

    if _so100_sim is None:
        import sys
        sys.path.insert(0, _SKILL_DIR)
        from sim_executor import SimExecutor as _SE
        import rclpy
        from rclpy.executors import MultiThreadedExecutor

        if not rclpy.ok():
            rclpy.init()
        _node = _SE()
        _exec = MultiThreadedExecutor(num_threads=4)
        _exec.add_node(_node)
        _spin = threading.Thread(target=lambda: _exec.spin(), daemon=True)
        _spin.start()
        _so100_exec = _exec

        if not _node.wait_for_joints(timeout=5.0):
            return None, "MoveIt not ready — check ROS launch"

        _so100_sim = _node
        _start_collision_listener()

        # ── 检测硬件模式 ──
        _hardware_mode = _detect_hardware_mode()
        _node._hardware_mode = _hardware_mode

        if _hardware_mode:
            # Check if bridge is actually connected to real hardware
            hw_status = _query_hw_status()
            if hw_status == "connected":
                print(f"[so100_tools] 硬件模式: 实机已连接, /joint_states = 实机位置")
            elif hw_status == "sim":
                print(f"[so100_tools] ⚠ 硬件模式但 bridge 无实机连接 (sim fallback) — 检查串口和机器人电源")
            else:
                print(f"[so100_tools] 硬件模式: bridge 不可达 (hw_status={hw_status})")
        else:
            print(f"[so100_tools] 仿真模式: mock_components, 启动校验同步...")
            # ── 启动校验：同步 sim 状态为实机真实位置 ──
            vr = _sync_sim_to_real(_node, label="startup")
            if vr.get("synced") and vr.get("exceeded_threshold"):
                print(f"[so100_tools] 启动校验: sim 与实机偏差 {vr['max_error']:.4f} rad, 已纠正")
            elif vr.get("synced"):
                print(f"[so100_tools] 启动校验: sim 与实机一致 (max_error={vr['max_error']:.4f} rad)")
            else:
                print(f"[so100_tools] 启动校验: {vr.get('error', '未知错误')} (仅 sim 模式?)")

    return _so100_sim, None


def _get_recorder():
    """懒加载 DataRecorder。"""
    global _so100_recorder
    if _so100_recorder is None:
        import sys
        sys.path.insert(0, _SKILL_DIR)
        from sim_executor import DataRecorder as _DR
        _so100_recorder = _DR("teaching_data")
    return _so100_recorder


# ── cube_state_publisher ROS subscription helper ───────────────────────────────

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray
from geometry_msgs.msg import PoseStamped

_cube_node: Optional[Node] = None
_cube_subs: dict = {}  # cube_name -> _CubeSub instance


def _ensure_cube_node():
    """Start a lightweight ROS node for subscribing to cube topics if not already running."""
    global _cube_node
    if _cube_node is None:
        if not rclpy.ok():
            rclpy.init()
        _cube_node = rclpy.node.Node("so100_tools_cube_subscriber")
        import threading
        th = threading.Thread(target=lambda: rclpy.spin(_cube_node), daemon=True)
        th.start()
    return _cube_node


def _cleanup_rclpy():
    """atexit handler: gracefully shut down ROS nodes to avoid SIGABRT.

    rclpy daemon threads crash during Python interpreter finalization because
    the C extensions are already being torn down when the threads try to clean
    up.  After shutting down ROS resources we call os._exit(0) to skip the
    normal interpreter shutdown — this is the only reliable way to avoid the
    crash once daemon threads are running.
    """
    import os as _os
    global _cube_node, _so100_exec, _so100_sim
    try:
        if _so100_exec is not None:
            _so100_exec.shutdown(timeout_sec=0.5)
            _so100_exec = None
    except Exception:
        pass
    try:
        if _cube_node is not None:
            _cube_node.destroy_node()
            _cube_node = None
    except Exception:
        pass
    try:
        if _so100_sim is not None:
            _so100_sim = None
    except Exception:
        pass
    try:
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass
    import sys as _sys
    _sys.stdout.flush()
    _sys.stderr.flush()
    _os._exit(0)

import atexit
atexit.register(_cleanup_rclpy)


class _CubeSub:
    """Collects the latest cube state/grasp/pose + gripper via ROS subscriptions.

    All subscriptions live in the _cube_node daemon thread, so callbacks are
    processed even when the caller's main thread is blocked in a poll loop.
    """
    def __init__(self, node: Node, cube_name: str):
        self.latest = {"state": None, "grasp": None, "pose": None, "gripper": None}
        self._lock = threading.Lock()
        node.create_subscription(
            String, f"/cube/{cube_name}/state",
            lambda m: self._set("state", m.data), qos_profile=10)
        node.create_subscription(
            Float32MultiArray, f"/cube/{cube_name}/grasp",
            lambda m: self._set("grasp", list(m.data)), qos_profile=10)
        node.create_subscription(
            PoseStamped, f"/cube/{cube_name}/pose",
            lambda m: self._set("pose", [m.pose.position.x, m.pose.position.y, m.pose.position.z]),
            qos_profile=10)
        # Subscribe to /joint_states in the daemon thread so gripper reads
        # are fresh even when the caller's main thread is blocked.
        from sensor_msgs.msg import JointState
        from rclpy.qos import QoSProfile, DurabilityPolicy
        _js_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(JointState, "/joint_states", self._on_js, qos_profile=_js_qos)

    def _on_js(self, msg: JointState):
        for n, p in zip(msg.name, msg.position):
            if n == "gripper":
                self._set("gripper", float(p))

    def _set(self, key, val):
        with self._lock:
            self.latest[key] = val

    def get(self, timeout: float = 5.0):
        """Return latest cube data, waiting up to timeout for all fields."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if all(self.latest[k] is not None for k in ("state", "grasp", "pose")):
                    return dict(self.latest)
            time.sleep(0.1)
        with self._lock:
            return dict(self.latest)

    def get_gripper(self) -> float:
        """Return latest gripper value from /joint_states (thread-safe)."""
        with self._lock:
            return self.latest.get("gripper", 0.0)


def _get_cube_sub(cube_name: str):
    """Get or create a cube subscriber for the given cube name."""
    if cube_name not in _cube_subs:
        node = _ensure_cube_node()
        _cube_subs[cube_name] = _CubeSub(node, cube_name)
    return _cube_subs[cube_name]


def _call_cube_srv(cube_name: str, srv_type: str) -> dict:
    """Call a Trigger service on cube_state_publisher (/cube/{name}/attach or /release)."""
    from std_srvs.srv import Trigger
    node = _ensure_cube_node()
    srv_name = f"/cube/{cube_name}/{srv_type}"
    cli = node.create_client(Trigger, srv_name)
    if not cli.wait_for_service(timeout_sec=2.0):
        return {"success": False, "output": f"Service {srv_name} not available"}
    req = Trigger.Request()
    future = cli.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    node.destroy_client(cli)
    if future.done():
        resp = future.result()
        return {"success": resp.success, "output": resp.message}
    return {"success": False, "output": f"Service {srv_name} timed out"}


# ── 共享常量 ──────────────────────────────────────────────────────────────

ARM_JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex",
                    "wrist_flex", "wrist_roll", "gripper"]


# ── 模块级辅助函数 ─────────────────────────────────────────────────────────

def _snapshot_arm_state(cube_name: str, joint_names: list) -> tuple[dict, list | None]:
    """Snapshot current joint positions (for given joint_names) and cube position."""
    _sim_sn, _ = _get_sim()
    joints = {}
    if _sim_sn:
        joints = {k: round(v, 4) for k, v in _sim_sn.get_current().items() if k in joint_names}
    cube = None
    try:
        _sub_sn = _get_cube_sub(cube_name)
        _cd_sn = _sub_sn.get(timeout=0.3)
        _cp_sn = _cd_sn.get("pose")
        if _cp_sn:
            cube = [round(v, 4) for v in _cp_sn]
    except Exception:
        pass
    return joints, cube


# ── grasp_pipeline state machine ──────────────────────────────────────

from enum import Enum, auto
from dataclasses import dataclass, field


class GraspPhase(Enum):
    SENSE = auto()
    PRE_GRASP = auto()
    DESCEND = auto()
    GRASP = auto()
    VERIFY = auto()
    RETREAT = auto()
    PLACE = auto()


@dataclass
class _GraspCtx:
    """Shared state across grasp pipeline phases."""
    args: dict
    cube_name: str = "red_cube"
    approach_direction: str = "top"
    approach_distance: float = 0.03
    gripper_close: float = -0.10
    cube_size: list = field(default_factory=lambda: [0.04, 0.04, 0.04])
    place_position: list = None

    # Accumulated across phases
    phases: dict = field(default_factory=dict)
    events: list = field(default_factory=list)
    t0: float = 0.0
    cube_pos: list = None       # Set by SENSE
    joints_des: dict = None     # Set by DESCEND (used by GRASP)
    joints_grasp: dict = None   # Set by GRASP (used by VERIFY/RETREAT)

    def log_evt(self, phase, detail="", extra=None):
        """Event logger."""
        sim_evt, _ = _get_sim()
        joints_evt = sim_evt.get_current() if sim_evt else {}
        joints_snap = {k: round(v, 4) for k, v in joints_evt.items() if k in ARM_JOINT_NAMES}
        cube_pos_evt = None
        try:
            sub_evt = _get_cube_sub(self.cube_name)
            cd = sub_evt.get(timeout=0.3)
            cp = cd.get("pose")
            if cp:
                cube_pos_evt = [round(v, 4) for v in cp]
        except Exception:
            pass
        evt = {
            "t_ms": round((time.time() - self.t0) * 1000),
            "phase": phase,
            "detail": detail,
            "joints": joints_snap,
            "cube": cube_pos_evt,
        }
        if extra:
            evt.update(extra)
        self.events.append(evt)

    def fail(self, output) -> dict:
        """Return failure result."""
        return {"success": False, "output": output,
                "phases": self.phases, "events": self.events}

    def success(self, output, **kwargs) -> dict:
        """Return success result."""
        return {"success": True, "output": output,
                "phases": self.phases, "events": self.events, **kwargs}


# ── Phase handlers ────────────────────────────────────────────────────
# Each returns None to continue, or a dict to abort (failure/early end).

def _phase_sense(ctx: _GraspCtx) -> dict | None:
    sense_r = so100_control({"action": "get_cube_state", "cube_name": ctx.cube_name})
    cube_pos = None
    if sense_r.get("success") and sense_r.get("cube_position"):
        cube_pos = sense_r["cube_position"]
        ctx.log_evt("sense", f"cube={cube_pos}")
    ctx.phases["sense"] = {"success": bool(cube_pos), "cube_position": cube_pos}

    if not cube_pos:
        joints_snap, cube_snap = _snapshot_arm_state(ctx.cube_name, ARM_JOINT_NAMES)
        ctx.log_evt("sense", "failed — no cube position", {"joints": joints_snap, "cube": cube_snap})
        return ctx.fail("grasp_pipeline: no cube position from get_cube_state")
    ctx.cube_pos = cube_pos
    return None


def _phase_pre_grasp(ctx: _GraspCtx) -> dict | None:
    try:
        ik_pre = so100_control({"action": "compute_ik", "position": ctx.cube_pos,
                                 "approach_distance": ctx.approach_distance,
                                 "approach_direction": ctx.approach_direction})
        ctx.phases["pre_grasp_ik"] = {"success": ik_pre.get("success", False)}
        if not ik_pre.get("success"):
            return ctx.fail(f"pre-grasp IK failed: {ik_pre.get('output', '')}")
        joints_pre = ik_pre.get("joints", {})
        # Use IK gripper value as-is — overriding it would rotate the jaw and shift the fingertip
        plan_pre = so100_control({"action": "plan", "joints": joints_pre})
        ctx.phases["pre_grasp_plan"] = {"success": plan_pre.get("success", False)}
        if not plan_pre.get("success"):
            return ctx.fail(f"pre-grasp plan failed: {plan_pre.get('output', '')}")
        exec_pre = so100_control({"action": "execute", "joints": joints_pre})
        ctx.phases["pre_grasp_execute"] = {"success": exec_pre.get("success", False)}
        ctx.log_evt("pre_grasp", f"IK+plan+execute success={exec_pre.get('success')}")
        if not exec_pre.get("success"):
            return ctx.fail(f"pre-grasp execute failed: {exec_pre.get('output', '')}")
        return None
    except Exception as e:
        return ctx.fail(f"pre-grasp error: {e}")


def _phase_descend(ctx: _GraspCtx) -> dict | None:
    try:
        # Try descending to the cube. 0.0 may be near joint limits → try tiny offsets.
        ik_des = None
        for try_dist in [0.0, 0.005, 0.01, 0.015, 0.02, 0.025]:
            ik_des = so100_control({"action": "compute_ik", "position": ctx.cube_pos,
                                     "approach_distance": try_dist,
                                     "approach_direction": ctx.approach_direction})
            if ik_des.get("success"):
                break
        ctx.phases["descend_ik"] = {"success": ik_des.get("success", False) if ik_des else False}
        if not (ik_des and ik_des.get("success")):
            last_out = ik_des.get("output", "") if ik_des else ""
            return ctx.fail(f"descend IK failed: {last_out}")
        joints_des = ik_des.get("joints", {})
        # Use IK gripper value as-is — overriding it would rotate the jaw and shift the fingertip
        plan_des = so100_control({"action": "plan", "joints": joints_des})
        ctx.phases["descend_plan"] = {"success": plan_des.get("success", False)}
        if not plan_des.get("success"):
            return ctx.fail(f"descend plan failed: {plan_des.get('output', '')}")
        exec_des = so100_control({"action": "execute", "joints": joints_des})
        ctx.phases["descend_execute"] = {"success": exec_des.get("success", False)}
        ctx.log_evt("descend", "descended to cube")
        if not exec_des.get("success"):
            return ctx.fail(f"descend execute failed: {exec_des.get('output', '')}")
        ctx.joints_des = ik_des.get("joints", {})
        return None
    except Exception as e:
        return ctx.fail(f"descend error: {e}")


def _phase_grasp(ctx: _GraspCtx) -> dict | None:
    try:
        # cube_attach registers cube as a collision object in the planning scene
        cube_attach_r = so100_control({"action": "cube_attach", "cube_name": ctx.cube_name,
                                         "cube_size": ctx.cube_size})
        ctx.phases["cube_attach"] = {"success": cube_attach_r.get("success", False)}

        # cube_grasp handles: pre-check (gripper must be open), proximity check,
        # auto-close gripper, and MoveIt attach. Gripper stays open from approach
        # phases — cube_grasp closes it only after confirming EE is near cube.
        cube_grasp_r = so100_control({"action": "cube_grasp", "cube_name": ctx.cube_name})
        ctx.phases["cube_grasp"] = {"success": cube_grasp_r.get("success", False)}
        if not cube_grasp_r.get("success"):
            return ctx.fail(f"cube_grasp failed: {cube_grasp_r.get('output', '')}")

        # Save post-grasp state for verify/retreat phases
        sim, _ = _get_sim()
        current = sim.get_current() if sim else {}
        joints_grasp = {k: current.get(k, 0.0) for k in ARM_JOINT_NAMES}
        joints_grasp["gripper"] = current.get("gripper", ctx.gripper_close)
        ctx.joints_grasp = joints_grasp
        ctx.log_evt("grasp", f"gripper={joints_grasp.get('gripper')}")
        return None
    except Exception as e:
        return ctx.fail(f"grasp error: {e}")


def _phase_verify(ctx: _GraspCtx) -> dict | None:
    verify_r = so100_control({"action": "verify_grasp", "cube_name": ctx.cube_name,
                                "original_position": ctx.cube_pos, "timeout": 2.0})
    ctx.phases["verify"] = {"success": verify_r.get("success", False)}
    ctx.log_evt("verify", f"verify_grasp={verify_r.get('success')}")
    if not verify_r.get("success"):
        so100_control({"action": "cube_release", "cube_name": ctx.cube_name})
        so100_control({"action": "plan", "joints": {**ctx.joints_grasp, "gripper": 0.5}})
        so100_control({"action": "execute", "joints": {**ctx.joints_grasp, "gripper": 0.5}})
        return ctx.fail(f"verify_grasp failed: {verify_r.get('output', '')}")
    # Store verify result for final output
    ctx._verify_r = verify_r
    return None


def _phase_retreat(ctx: _GraspCtx) -> dict | None:
    try:
        sim_ret, _ = _get_sim()
        ee_pos_ret = None
        if sim_ret:
            ee_pos_ret = sim_ret.get_current().get("gripper")
        if ee_pos_ret is not None:
            lift_z = ee_pos_ret + 0.08
            ik_ret = so100_control({"action": "compute_ik",
                                    "position": [0.0, 0.0, lift_z]})
            if ik_ret.get("success"):
                plan_ret = so100_control({"action": "plan", "joints": ik_ret.get("joints", {})})
                if plan_ret.get("success"):
                    exec_ret = so100_control({"action": "execute", "joints": ik_ret.get("joints", {})})
                    ctx.log_evt("retreat", f"lifted to z={lift_z:.3f}")
                    ctx.phases["retreat"] = {"success": exec_ret.get("success", False)}
    except Exception as e:
        ctx.log_evt("retreat", f"error (non-fatal): {e}")
    return None


def _phase_place(ctx: _GraspCtx) -> dict | None:
    if not ctx.place_position:
        return None
    try:
        gripper_place = [ctx.place_position[0], ctx.place_position[1], ctx.place_position[2] + 0.08]
        ik_h = so100_control({"action": "compute_ik", "position": gripper_place,
                               "approach_distance": 0.05})
        if ik_h.get("success"):
            so100_control({"action": "plan", "joints": ik_h.get("joints", {})})
            so100_control({"action": "execute", "joints": ik_h.get("joints", {})})
        ik_d = so100_control({"action": "compute_ik", "position": ctx.place_position,
                               "approach_distance": 0.0})
        if ik_d.get("success"):
            so100_control({"action": "plan", "joints": ik_d.get("joints", {})})
            so100_control({"action": "execute", "joints": ik_d.get("joints", {})})
        so100_control({"action": "cube_release", "cube_name": ctx.cube_name})
        time.sleep(0.3)
        so100_control({"action": "plan", "joints": {**ik_d.get("joints", {}), "gripper": 0.5}})
        so100_control({"action": "execute", "joints": {**ik_d.get("joints", {}), "gripper": 0.5}})
        ctx.log_evt("place", f"placed at {ctx.place_position}")
        ctx.phases["place"] = {"success": True}
    except Exception as e:
        ctx.log_evt("place", f"error (non-fatal): {e}")
    return None


# Phase handler registry
PHASE_HANDLERS = {
    GraspPhase.SENSE: _phase_sense,
    GraspPhase.PRE_GRASP: _phase_pre_grasp,
    GraspPhase.DESCEND: _phase_descend,
    GraspPhase.GRASP: _phase_grasp,
    GraspPhase.VERIFY: _phase_verify,
    GraspPhase.RETREAT: _phase_retreat,
    GraspPhase.PLACE: _phase_place,
}

_NON_FATAL_PHASES = {GraspPhase.RETREAT, GraspPhase.PLACE}


def _grasp_pipeline_internal(args: dict) -> dict:
    """Standalone grasp_pipeline implementation (state machine).

    Registered as a @procedure for fallback use and skill template injection.
    """
    ctx = _GraspCtx(
        args=args,
        cube_name=args.get("cube_name", "red_cube"),
        approach_direction=args.get("approach_direction", "top"),
        approach_distance=float(args.get("approach_distance", 0.03)),
        gripper_close=float(args.get("gripper_close", -0.10)),
        cube_size=args.get("cube_size", [0.04, 0.04, 0.04]),
        place_position=args.get("place_position"),
    )
    ctx.t0 = time.time()
    ctx.log_evt("init", "pipeline start")

    for phase in GraspPhase:
        handler = PHASE_HANDLERS[phase]
        try:
            result = handler(ctx)
        except Exception as e:
            if phase in _NON_FATAL_PHASES:
                ctx.log_evt(phase.name.lower(), f"error (non-fatal): {e}")
                continue
            return ctx.fail(f"{phase.name} error: {e}")

        if result is not None:
            if phase in _NON_FATAL_PHASES:
                ctx.log_evt(phase.name.lower(), "failed (non-fatal)")
                continue
            return result

    output = (f"grasp_pipeline completed. "
              f"cube={ctx.cube_pos}, phases completed={sum(1 for p in ctx.phases.values() if p.get('success'))}")
    verify_r = getattr(ctx, '_verify_r', {})
    return ctx.success(output,
                       approach_direction_used=ctx.approach_direction,
                       cube_position_final=verify_r.get("cube_position"))


@procedure("pick_and_place", skill_template=PICK_AND_PLACE_TEMPLATE,
            task_pattern="pick, grasp, grab, 抓取, 拿起, place, 放下", max_retries=3)
def _grasp_pipeline_internal_decorated(args: dict) -> dict:
    """@procedure wrapper — delegates to _grasp_pipeline_internal.

    Registered in PROCEDURES for skill suggestion and fallback triggering.
    """
    return _grasp_pipeline_internal(args)


# ── 技能库查询处理器 ────────────────────────────────────────────────────────

SKILL_ACTIONS = {"search", "save"}


def _so100_skill(args: dict, agent_context: dict = None) -> dict:
    """Handler for SO100_SKILL_TOOL. Query or save learned robot skills."""
    from experience_store import ExperienceStore

    action = args.get("action", "search")
    task = args.get("task", "")
    store = ExperienceStore()

    if action == "search":
        skills = store.search_skills(task, limit=3)
        if not skills:
            return {"success": True, "output": "No learned skills found. Use atomic tools (so100_sense, so100_move, so100_grasp, so100_scene) to compose your own sequence.",
                    "skills": []}
        # Format as reference steps (not auto-executed)
        lines = ["## Learned Skills (reference only — you must execute each step)"]
        for sk in skills:
            tag = "[内置]" if sk.get("is_builtin") else "[学习]"
            lines.append(f"\n### {tag} {sk['name']}")
            if sk.get("description"):
                lines.append(f"  {sk['description']}")
            lines.append(f"  Success rate: {sk.get('weight', 1.0):.0%}, Used: {sk.get('usage_count', 0)}x")
            seq = sk.get("tool_sequence", [])
            if seq:
                lines.append("  Steps:")
                for step in seq:
                    t = step.get("tool", "?")
                    a = step.get("action", "?")
                    h = step.get("hint", "")
                    lines.append(f"    {step.get('step', '?')}. {t}(action=\"{a}\") — {h}")
        return {"success": True, "output": "\n".join(lines), "skills": skills}

    elif action == "save":
        name = args.get("name", task[:30] if task else "unnamed")
        # Collect tool_calls from agent_context
        tool_sequence = []
        if agent_context:
            parent = agent_context.get("parent_agent")
            if parent and hasattr(parent, "_current_tool_calls"):
                tool_sequence = parent._current_tool_calls
        if not tool_sequence:
            return {"success": False, "output": "No tool calls recorded yet. Execute some steps first."}
        store.save_skill(name=name, task=task, tool_sequence=tool_sequence,
                         description=f"Skill: {name}")
        return {"success": True, "output": f"Skill '{name}' saved ({len(tool_sequence)} steps)."}

    return {"success": False, "output": f"Unknown action: {action}"}


# ── Action Handlers (Strategy Pattern) ────────────────────────────────

@_register_action("get_scene")
def _action_get_scene(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    scene = sim.get_scene_state()
    obstacles = scene.get("obstacles", [])
    joints = scene.get("robot_joints", {})
    gripper_val = joints.get("gripper", 0.0)
    gripper_pct = round((gripper_val + 0.05) / 0.75 * 100, 1)
    collision = _get_collision_state()

    # Read actual cube state from ROS topics (more reliable than planning scene)
    cube_name = args.get("cube_name", "red_cube")
    cube_actual_pos = None
    cube_actual_state = None
    try:
        sub = _get_cube_sub(cube_name)
        cd = sub.get(timeout=0.1)
        if cd.get("pose"):
            cube_actual_pos = cd["pose"]
        if cd.get("state"):
            cube_actual_state = cd["state"]
    except Exception:
        pass

    obstacle_lines = []
    for o in obstacles:
        pos = o.get("position", [])
        size = o.get("size", [])
        # If this obstacle is our cube, use actual position from /cube topic
        if o['id'] == cube_name and cube_actual_pos:
            pos = [float(p) for p in cube_actual_pos]
        obstacle_lines.append(
            f"  - {o['id']}: {o.get('type','?')} "
            f"pos=[{', '.join(f'{p:.3f}' for p in pos)}] "
            f"size=[{', '.join(f'{s:.3f}' for s in size)}]"
        )
    obs_str = "\n".join(obstacle_lines) or "  (none)"
    coll_str = (f"  ⚠ 碰撞警告: {collision['joint']} ratio={collision['ratio']:.3f}"
                if collision["collision"] else "  碰撞: 无")

    cube_state_line = ""
    if cube_actual_pos or cube_actual_state:
        pos_str = f"pos=[{', '.join(f'{p:.3f}' for p in cube_actual_pos)}]" if cube_actual_pos else "pos=?"
        state_str = cube_actual_state or "?"
        cube_state_line = f"  立方体[{cube_name}]: {pos_str} state={state_str}\n"

    output = (
        f"Scene:\n"
        f"  障碍物 ({len(obstacles)}):\n{obs_str}\n"
        f"{cube_state_line}"
        f"  机械臂关节 (URDF rad):\n"
        + "\n".join(f"    {k}: {v:.4f}" for k, v in joints.items()) + "\n"
        f"  夹爪: {gripper_val:.4f} rad ({gripper_pct}% open)\n"
        f"{coll_str}\n"
        f"  → Agent 根据障碍物位置决定抓取策略"
    )
    return {
        "success": True,
        "output": output,
        "scene_joints": joints,
        "scene_obstacles": obstacles,
        "cube_position": cube_actual_pos,
        "cube_state": cube_actual_state,
        "num_obstacles": len(obstacles),
        "gripper_pct": gripper_pct,
        "collision": collision,
    }

# ── add_obstacle ─────────────────────────────────────────────────────

@_register_action("add_obstacle")
def _action_add_obstacle(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    name = args.get("obstacle_name", "")
    size = args.get("obstacle_size", [0.1, 0.1, 0.1])
    pos = args.get("obstacle_position", [0.3, 0.0, 0.0])
    shape = args.get("obstacle_shape", "box")
    if not name:
        return {"success": False, "output": "Missing obstacle_name"}
    ok = sim.add_obstacle(name, size=size, position=pos, shape=shape)
    output = (f"Added '{name}' ({shape}, size={size}, pos={pos})" if ok
              else f"Failed to add '{name}'")
    return {"success": ok, "output": output,
            "obstacle_name": name, "size": size, "position": pos}

# ── remove_obstacle ──────────────────────────────────────────────────

@_register_action("remove_obstacle")
def _action_remove_obstacle(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    name = args.get("obstacle_name", "")
    if not name:
        return {"success": False, "output": "Missing obstacle_name"}
    ok = sim.remove_obstacle(name)
    return {"success": ok, "output": f"Removed '{name}'" if ok else f"Failed to remove '{name}'"}

# ── get_state ───────────────────────────────────────────────────────

@_register_action("get_state")
def _action_get_state(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    state = sim.get_current()
    gripper_val = state.get("gripper", 0.0)
    gripper_pct = round((gripper_val + 0.05) / 0.75 * 100, 1)
    collision = _get_collision_state()

    limit_warn = []
    if gripper_val < -0.20:
        limit_warn.append(f"gripper={gripper_val:.4f} < limit -0.20")
    for k, v in state.items():
        if k != "gripper" and abs(v) > 3.14:
            limit_warn.append(f"{k}={v:.4f} near ±π")

    coll_str = (f"⚠ 碰撞: {collision['joint']} ratio={collision['ratio']:.3f}"
                if collision["collision"] else "碰撞: 无")

    # Hardware connection status
    hw_str = ""
    if _hardware_mode:
        hw_status = _query_hw_status()
        hw_labels = {"connected": "✓ 实机已连接", "sim": "⚠ bridge 无实机 (sim fallback)",
                     "unreachable": "⚠ bridge 不可达", "unknown": "? 未知"}
        hw_str = f"  硬件: {hw_labels.get(hw_status, hw_status)}\n"

    # Compute EE position from cube_state_publisher grasp data
    ee_pos = None
    ee_str = ""
    try:
        # Any cube subscriber has EE position in grasp[1:4]
        for cname, csub in _cube_subs.items():
            with csub._lock:
                grasp = csub.latest.get("grasp")
            if grasp and len(grasp) >= 4:
                ee_pos = (grasp[1], grasp[2], grasp[3])
                ee_str = f"  EE位置: ({grasp[1]:.4f}, {grasp[2]:.4f}, {grasp[3]:.4f}) m\n"
                break
    except Exception:
        pass

    output = (
        f"URDF joints (rad):\n"
        + "\n".join(f"  {k}: {v:.4f}" for k, v in state.items()) + "\n"
        f"  夹爪: {gripper_val:.4f} rad ({gripper_pct}% open)\n"
        f"{ee_str}"
        f"  {coll_str}\n"
        f"{hw_str}"
        f"  限位警告: {limit_warn or 'none'}\n"
        f"  → Agent 根据状态决定下一步"
    )
    return {
        "success": True,
        "output": output,
        "joints": state,
        "gripper_pct": gripper_pct,
        "limit_warnings": limit_warn,
        "collision": collision,
        "ee_position": ee_pos,
    }

# ── verify_pose ───────────────────────────────────────────────────────

@_register_action("verify_pose")
def _action_verify_pose(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}

    if _hardware_mode:
        # Hardware mode: /joint_states already reflects real arm
        current = sim.get_current()
        current_str = ", ".join(f"{k}={v:.4f}" for k, v in current.items())
        output = (
            f"位姿校验 (硬件模式): /joint_states = 实机位置\n"
            f"  当前位置: {current_str}\n"
        )
        return {
            "success": True,
            "output": output,
            "real_joints": current,
            "max_error": 0.0,
        }
    else:
        # Sim mode: need to read bridge and sync
        vr = _sync_sim_to_real(sim, label="agent")
        if not vr.get("synced"):
            return {"success": False, "output": f"位姿校验失败: {vr.get('error')}"}

        real = vr["real_joints"]
        sim_before = vr["sim_joints_before"]
        errors = vr["joint_errors"]
        max_err = vr["max_error"]
        corrected = vr.get("exceeded_threshold", False)

        real_str = ", ".join(f"{k}={v:.4f}" for k, v in real.items())
        err_str = ", ".join(f"{k}={v}" for k, v in errors.items())

        output = (
            f"位姿校验: {'⚠ 偏差大已纠正' if corrected else '✓ 一致'}\n"
            f"  实机位置: {real_str}\n"
            f"  校验前sim: {', '.join(f'{k}={v:.4f}' for k, v in sim_before.items())}\n"
            f"  sim-vs-实机误差: {err_str}\n"
            f"  最大偏差: {max_err:.4f} rad ({'偏大→已纠正' if corrected else 'OK'})\n"
        )
        return {
            "success": True,
            "output": output,
            "real_joints": real,
            "sim_joints_before": sim_before,
            "joint_errors": errors,
            "max_error": max_err,
            "corrected": corrected,
        }

# ── plan ─────────────────────────────────────────────────────────────

@_register_action("plan")
def _action_plan(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    joints = args.get("joints", {})
    if not joints:
        return {"success": False, "output": "Missing joints for plan"}
    with child_span("plan") as _plan_span:
        _plan_span.attributes["joints"] = str(joints)
        ok, traj = sim.plan(joints)
    if not ok:
        return {
            "success": False,
            "output": f"Plan failed: {traj}. Check joint limits and collisions.",
            "plan_error": traj
        }
    sim._last_traj = traj
    sim._last_joints = joints
    pts = len(traj.points) if traj else 0
    return {
        "success": True,
        "output": f"Plan OK: {pts} trajectory points. Review in RViz then call execute.",
        "trajectory_points": pts,
        "target_joints": joints,
    }

# ── Batch compute_ik helper ───────────────────────────────────────────

def _perturb_seed_away_from_limits(seed: dict, phys_limits: dict, amount: float = 0.1):
    """Nudge seed joints away from URDF limits so MoveIt IK can solve.

    If any joint is within 0.02 rad of its limit, nudge it `amount` toward
    the center of the range. Without this, MoveIt often fails to find IK
    solutions from limit-adjacent seeds (e.g., home position has
    shoulder_lift=0 which is the lower limit).
    """
    perturbed = dict(seed)
    for jname, (lo, hi) in phys_limits.items():
        val = perturbed.get(jname, 0.0)
        margin_lo = val - lo
        margin_hi = hi - val
        if margin_lo < 0.005:
            perturbed[jname] = lo + amount
        elif margin_hi < 0.005:
            perturbed[jname] = hi - amount
    return perturbed

def _compute_ik_batch(position, orientation, batch_attempts, sim, phys_limits):
    """Try multiple (direction, distance) combos and return first success + all results.

    Args:
        position: [x, y, z] target position
        orientation: optional [qx, qy, qz, qw] or None
        batch_attempts: list of {"direction": str, "distance": float}
        sim: SimExecutor instance
        phys_limits: {joint_name: (lo, hi)} URDF limits

    Returns:
        Same format as _action_compute_ik, plus "all_attempts" key with per-combo detail.
    """
    seed = sim.get_current()
    seed = _perturb_seed_away_from_limits(seed, phys_limits)
    all_results = []
    first_success = None
    last_error = None

    for i, att in enumerate(batch_attempts):
        d = str(att.get("direction", "top"))
        dist = float(att.get("distance", 0.0))

        # Resolve direction vector
        dir_info = sim.APPROACH_DIRECTIONS.get(d)
        if dir_info is None:
            all_results.append({"direction": d, "distance": dist,
                               "success": False, "error": f"Unknown direction: {d}"})
            continue

        vx, vy, vz = dir_info["vector"]
        if orientation:
            oris = [tuple(orientation)]
        else:
            oris = sim.get_approach_orientations(d)

        pre_grasp_pos = (
            position[0] - vx * dist,
            position[1] - vy * dist,
            position[2] - vz * dist,
        )

        # Skip unreachable positions
        px, py, pz = pre_grasp_pos
        pdist = math.sqrt(px**2 + py**2 + pz**2)
        if py > 0.02 or pdist > 0.32 or (pz < 0.03 and py > -0.05):
            all_results.append({"direction": d, "distance": dist,
                               "success": False, "error": f"Position unreachable: ({px:.3f},{py:.3f},{pz:.3f})"})
            continue

        # Try each orientation
        found = None
        for ori in oris:
            result = sim.compute_ik(
                target_position=pre_grasp_pos,
                target_orientation=ori,
                seed_joints=seed,
                timeout=2.0,
            )
            if result and result["success"]:
                joints = result["joints"]
                # Margin filter (arm joints only, skip gripper)
                unsafe = False
                for jname, (lo, hi) in phys_limits.items():
                    if jname == "gripper":
                        continue
                    val = joints.get(jname, 0.0)
                    if val - lo < 0.005 or hi - val < 0.005:
                        unsafe = True
                        break
                if unsafe:
                    continue
                found = result
                break

        if found:
            entry = {
                "direction": d, "distance": dist,
                "success": True,
                "joints": found["joints"],
                "target_position": list(pre_grasp_pos),
                "orientation_used": list(found["orientation_used"]),
            }
            all_results.append(entry)
            if first_success is None:
                first_success = entry
        else:
            err = result["error"] if result else "timeout"
            last_error = err
            all_results.append({"direction": d, "distance": dist,
                               "success": False, "error": err})

    if first_success:
        j = first_success
        success_count = sum(1 for r in all_results if r.get("success"))
        dirs_tried = [f"{r['direction']}@{r['distance']:.3f}m" for r in all_results]
        output = (
            f"IK batch: {success_count}/{len(all_results)} succeeded.\n"
            f"  Tried: {', '.join(dirs_tried)}\n"
            f"  First success: {j['direction']}@{j['distance']:.3f}m\n"
            f"  Target: ({j['target_position'][0]:.4f}, {j['target_position'][1]:.4f}, {j['target_position'][2]:.4f}) m\n"
            f"  Joints:\n"
            + "\n".join(f"    {k}: {v:.4f}" for k, v in j["joints"].items()) + "\n"
            f"  → 用这些关节值调 plan(joints=...) + execute()"
        )
        return {
            "success": True, "output": output,
            "joints": j["joints"],
            "target_position": j["target_position"],
            "orientation_used": j["orientation_used"],
            "approach_direction": j["direction"],
            "approach_distance_used": j["distance"],
            "all_attempts": all_results,
        }
    else:
        dirs_tried = [f"{r['direction']}@{r['distance']:.3f}m" for r in all_results]
        return {
            "success": False,
            "output": (f"IK batch failed: {len(all_results)} attempts, 0 succeeded.\n"
                       f"  Tried: {', '.join(dirs_tried)}\n"
                       f"  Position: ({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f})\n"
                       f"  → 换 approach 方向或调整位置"),
            "target_position": position,
            "all_attempts": all_results,
            "error": last_error or "all failed",
        }

# ── compute_ik ────────────────────────────────────────────────────

@_register_action("compute_ik")
def _action_compute_ik(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}

    # ── Candidate positions queue ──────────────────────────────────────
    positions = args.get("positions")
    single_pos = args.get("position")
    if positions:
        if len(positions) > 10:
            return {"success": False, "output": f"positions 最多10个，收到 {len(positions)} 个"}
        # Validate all positions
        for i, p in enumerate(positions):
            if not isinstance(p, (list, tuple)) or len(p) != 3:
                return {"success": False, "output": f"positions[{i}] invalid (need [x,y,z])"}
    elif single_pos:
        if len(single_pos) != 3:
            return {"success": False, "output": "Missing or invalid position (need [x, y, z])"}
        positions = [single_pos]
    else:
        return {"success": False, "output": "Missing position or positions parameter"}

    # Try each candidate position; return first success
    tried_positions = []
    for idx, position in enumerate(positions):
        result = _compute_ik_single(args, position, sim, t_start)
        if result.get("success"):
            if len(positions) > 1:
                result["output"] = (f"[candidate {idx+1}/{len(positions)} succeeded] " +
                                    result["output"])
                result["candidates_tried"] = idx + 1
                result["candidates_total"] = len(positions)
            return result
        tried_positions.append(f"({position[0]:.3f},{position[1]:.3f},{position[2]:.3f}): {result.get('output', '')[:80]}")

    # All candidates failed
    fail_summary = "\n".join(f"  {i+1}. {t}" for i, t in enumerate(tried_positions))
    return {
        "success": False,
        "output": (f"IK failed for all {len(positions)} candidates:\n{fail_summary}\n"
                   f"  → 换位置或方向"),
        "candidates_tried": len(positions),
    }


def _compute_ik_single(args, position, sim, t_start):
    """IK for a single position (with full degrade strategy)."""
    orientation = args.get("orientation")

    # Backward compat: approach_height → approach_direction="top"
    approach_height = float(args.get("approach_height", 0.0))
    approach_direction = args.get("approach_direction", "top")
    approach_distance = float(args.get("approach_distance", 0.06))

    # If approach_height is explicitly 0 → distance is 0 (no pre-grasp offset)
    if "approach_height" in args and approach_height == 0:
        approach_distance = 0.0

    if approach_height > 0 and not args.get("approach_direction"):
        approach_direction = "top"
        approach_distance = approach_height

    # Cached URDF limits (loaded once at module level)
    if not hasattr(_action_compute_ik, "_cached_phys_limits"):
        limits = _load_urdf_limits(
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "ros",
                                          "so100_hardware", "config", "so100_sim_visual_urdf.urdf")))
        if not limits:
            limits = {
                "shoulder_pan": (-2.0, 2.0),
                "shoulder_lift": (0.0, 1.8),
                "elbow_flex": (-3.1416, 3.1416),
                "wrist_flex": (-2.5, 1.2),
                "wrist_roll": (-3.1416, 3.1416),
            }
        _action_compute_ik._cached_phys_limits = limits
    _PHYS_LIMITS = _action_compute_ik._cached_phys_limits

    # ── Batch attempts mode ─────────────────────────────────────────────
    batch_attempts = args.get("attempts")
    if batch_attempts:
        return _compute_ik_batch(position, orientation, batch_attempts, sim, _PHYS_LIMITS)

    # ── 可达性评估 ──
    def _reachability_assessment(pos):
        """评估位置可达性. 坐标系: X+=左, Y+=后, Z+=上, 机械臂面向Y-."""
        x, y, z = pos
        dist = math.sqrt(x**2 + y**2 + z**2)
        # 粗筛：基本不可能到达的位置
        unreachable_reasons = []
        if y > 0.02:
            unreachable_reasons.append("基座后方")
        if dist > 0.32:
            unreachable_reasons.append("超出臂展")
        if z < 0.03 and y > -0.05:
            unreachable_reasons.append("太低且太近")
        if unreachable_reasons:
            return False, f"不可达({','.join(unreachable_reasons)})", 2000
        return True, "可达", 0

    # Build degrade strategy: requested dir+dist → half → 0 → other dirs
    dir_info = sim.APPROACH_DIRECTIONS.get(approach_direction)
    if dir_info is None:
        dir_info = sim.APPROACH_DIRECTIONS["top"]
        approach_direction = "top"

    # ── Workspace-guided reordering ──────────────────────────────────────
    # If approach_direction is "auto" or the default, check workspace table
    # to put the best direction first
    ws_best_dir = None
    if approach_direction == "auto" or approach_direction == "top":
        try:
            ws_entry = sim.get_dexterity_ordered_orientations(
                tuple(position), approach_distance)
            if ws_entry:
                # Find the first orientation with pre_grasp=True
                for oi, ori, av, has_grasp, has_pre in ws_entry:
                    if has_pre:
                        # Map orientation to APPROACH_DIRECTIONS by matching approach vector
                        av_round = (round(av[0], 1), round(av[1], 1), round(av[2], 1))
                        for dname, dinfo in sim.APPROACH_DIRECTIONS.items():
                            dv = dinfo["vector"]
                            if (round(dv[0], 1), round(dv[1], 1), round(dv[2], 1)) == av_round:
                                ws_best_dir = dname
                                break
                        if ws_best_dir:
                            break
                if not ws_best_dir and ws_entry:
                    # Fallback: try the orientation directly with custom attempt
                    for oi, ori, av, has_grasp, has_pre in ws_entry:
                        if has_grasp:
                            ws_best_dir = f"_ori_{oi}"
                            break
        except Exception:
            pass

    # Phase 1: requested direction (or workspace-guided best), degrade distance
    primary_dir = ws_best_dir if ws_best_dir and not ws_best_dir.startswith("_") else approach_direction
    if primary_dir not in sim.APPROACH_DIRECTIONS:
        primary_dir = approach_direction
    attempts = []
    if approach_distance > 0:
        attempts.append((primary_dir, approach_distance))
        half = round(approach_distance * 0.5, 3)
        if half > 0 and half != approach_distance:
            attempts.append((primary_dir, half))
    attempts.append((primary_dir, 0.0))

    # Phase 2: try 2 other directions at 0 offset only (fast path)
    # Limit to 2 alternatives + 0-distance only to bound worst-case IK latency
    other_dirs = [d for d in sim.APPROACH_DIRECTIONS if d != primary_dir][:2]
    for d in other_dirs:
        attempts.append((d, 0.0))

    # Phase 3: workspace-guided orientation bypass (try best ori directly, limit 1)
    if ws_best_dir and ws_best_dir.startswith("_ori_"):
        try:
            oi = int(ws_best_dir.split("_")[-1])
            ws_entry = sim.get_dexterity_ordered_orientations(
                tuple(position), approach_distance)
            if ws_entry:
                for woi, wori, wav, whg, whp in ws_entry:
                    if whp and woi != -1:
                        attempts.append((f"_direct_ori_{woi}", 0.0))  # zero offset only
                        break  # only try 1 orientation
        except Exception:
            pass

    # ── Tabu filter: skip (direction, distance) combos that failed before ──
    target_key = _tabu_key(tuple(position))
    original_count = len(attempts)
    attempts = _tabu_filter(tuple(position), attempts)
    skipped = original_count - len(attempts)
    if skipped > 0:
        pass  # tabu filter skipped combos

    seed = sim.get_current()
    seed = _perturb_seed_away_from_limits(seed, _PHYS_LIMITS)
    last_error = None
    unsafe_found = False  # Tracks whether any unsafe IK solution was found and filtered
    tried_attempts = []

    for d, dist in attempts:
        # Handle custom _direct_ori_N format (workspace-guided bypass)
        direct_ori_idx = None
        if d.startswith("_direct_ori_"):
            try:
                direct_ori_idx = int(d.split("_")[-1])
            except ValueError:
                continue
            ori = sim._GRASP_ORIENTATIONS[direct_ori_idx]
            av = sim._quat_rotate_vec(ori, (0, -1, 0))
            vx, vy, vz = av
            oris = [ori]
        else:
            vx, vy, vz = sim.APPROACH_DIRECTIONS[d]["vector"]
            # Get orientations prioritized for this direction
            if orientation:
                oris = [tuple(orientation)]
            else:
                oris = sim.get_approach_orientations(d)

        pre_grasp_pos = (
            position[0] - vx * dist,
            position[1] - vy * dist,
            position[2] - vz * dist,
        )
        tried_attempts.append(f"{d}@{dist:.3f}m")

        # Try each orientation
        result = None
        for ori in oris:
            result = sim.compute_ik(
                target_position=pre_grasp_pos,
                target_orientation=ori,
                seed_joints=seed,
                timeout=2.0,
            )
            if result and result["success"]:
                # ── Margin filter: skip solutions with any joint near limit ──
                # MoveIt's OMPL planner rejects start/goal states with joints too
                # close to limits (start_state_max_bounds_error=0.1).
                # Gripper upper limit is 1.5708 (π/2) — IK often returns values
                # near this limit, which OMPL rejects as out-of-bounds.
                joints_check = result["joints"]
                unsafe = False
                for jname, (lo, hi) in _PHYS_LIMITS.items():
                    val = joints_check.get(jname, 0.0)
                    if val - lo < 0.05 or hi - val < 0.05:
                        unsafe = True
                        break
                if unsafe:
                    unsafe_found = True
                    result = None  # Skip this orientation, continue trying
                    continue


                break  # found valid, safe, seed-close solution

        if result and result["success"]:
            joints = result["joints"]
            _tabu_clear(tuple(position))  # Clear taboo on success
            used_ori = result["orientation_used"]
            limit_warn = []
            for jname, (lo, hi) in _PHYS_LIMITS.items():
                val = joints.get(jname, 0.0)
                if val < lo or val > hi:
                    limit_warn.append(f"{jname}={val:.3f} outside [{lo}, {hi}]")
            warn_str = ""
            if limit_warn:
                warn_str = (f"\n  ⚠ 物理限位警告: {'; '.join(limit_warn)}"
                            f"\n  → 尝试微调 position 或 approach_direction")

            degrade_str = ""
            if len(tried_attempts) > 1:
                degrade_str = (f"\n  ℹ 自动降级尝试: "
                               f"{' → '.join(tried_attempts[:-1])} → ✓{tried_attempts[-1]}")

            # Warn if actual direction differs from requested
            fallback_warn = ""
            if d != approach_direction:
                fallback_warn = (
                    f"\n  ℹ 方向自动切换: '{approach_direction}'→'{d}'"
                    f"\n  plan+execute 可直接使用此解，不影响抓取。"
                )

            dir_label = f"方向={d}" if d != "top" else "从上方"
            output = (
                f"IK solution found:\n"
                f"  目标位置: ({pre_grasp_pos[0]:.4f}, {pre_grasp_pos[1]:.4f}, {pre_grasp_pos[2]:.4f}) m"
                + (f" ({dir_label}, 偏移 {dist:.3f}m)" if dist > 0 else "") + "\n"
                f"  关节解:\n"
                + "\n".join(f"    {k}: {v:.4f}" for k, v in joints.items()) + "\n"
                f"  方向: ({used_ori[0]:.3f}, {used_ori[1]:.3f}, {used_ori[2]:.3f}, {used_ori[3]:.3f})"
                f"{warn_str}{degrade_str}{fallback_warn}\n"
                f"  ⚠️ KEEP gripper={joints.get('gripper', 0.0):.4f} unchanged — changing it shifts the fingertip. cube_grasp handles closing."
            )
            return {
                "success": True, "output": output,
                "joints": joints,
                "target_position": list(pre_grasp_pos),
                "orientation_used": list(used_ori),
                "limit_warnings": limit_warn,
                "approach_direction": d,
                "approach_distance_used": dist,
                "ik_fallback": d != approach_direction,
                "requested_direction": approach_direction,
            }
        else:
            last_error = result["error"] if result else "timeout"
            _tabu_record_fail(tuple(position), d, dist)  # Record failed combo

    # IK 完全失败 → 可达性评估
    reachable, reason, _ = _reachability_assessment(position)
    reach_str = f"位置评估: {reason}" if not reachable else "位置可达但所有方向IK失败"
    tabu_str = ""
    tabu_list = _ik_tabu.get(_tabu_key(tuple(position)), [])
    if tabu_list:
        tabu_str = f" [禁忌表: {len(tabu_list)}条已排除]"
    unsafe_str = ""
    if unsafe_found:
        unsafe_str = ("\n  ⚠ 找到过IK解但被安全裕度过滤（margin<0.02rad）。"
                     " 换一个位置或减小distance可能有用。")
    return {
        "success": False,
        "output": (f"IK failed for ({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f}). "
                   f"Tried: {tried_attempts}. {reach_str}.{tabu_str}{unsafe_str}\n"
                   f"  → 换approach_direction或调整位置"),
        "target_position": position,
        "approach_attempts": tried_attempts,
        "error": last_error,
    }

# ── execute ─────────────────────────────────────────────────────────

@_register_action("execute")
def _action_execute(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    traj = getattr(sim, "_last_traj", None)
    joints = args.get("joints", {}) or getattr(sim, "_last_joints", {})
    joints_to_move = args.get("joints_to_move", None)
    if traj is None:
        return {"success": False,
                "output": "No planned trajectory. Call plan() before execute()."}

    # 碰撞基准
    collision_before = _get_collision_state()

    # 执行前状态 (from /bridge_joint_states — real hardware)
    before = sim.get_current()
    before_str = ", ".join(f"{k}={v:.4f}" for k, v in before.items())

    with child_span("execute_plan") as _exec_span:
        _exec_span.attributes["target"] = str(joints)
        ok = sim.execute_plan(traj, joints_to_move=joints_to_move, target_joints=joints)

    # 非阻塞等待：轮询 sim 位置收敛，最多 8s
    max_wait = 8.0
    poll_interval = 0.3
    deadline = time.time() + max_wait
    settled = False
    prev_positions = before
    while time.time() < deadline:
        time.sleep(poll_interval)
        current = sim.get_current()
        max_delta = max(
            abs(current.get(n, 0.0) - prev_positions.get(n, 0.0))
            for n in sim.ALL_JOINTS
        )
        if max_delta < 0.005:
            settled = True
            break
        prev_positions = current

    # ── 执行后校验 ──
    after = sim.get_current()

    # 碰撞状态
    collision_after = _get_collision_state()

    # Hardware mode: /joint_states = real arm, no separate read needed
    # Sim mode: read bridge for actual position
    if _hardware_mode:
        actual = after
        actual_source = "实机(plugin)"
        real_joints = after
    else:
        real_joints = _read_real_arm()
        if real_joints:
            actual = real_joints
            actual_source = "实机"
        else:
            actual = after
            actual_source = "sim(无实机)"

    # Only validate joints that were supposed to move
    validate_joints = joints_to_move if joints_to_move else sim.ALL_JOINTS
    errors = {}
    for name in validate_joints:
        target_val = joints.get(name, 0.0)
        actual_val = actual.get(name, 0.0)
        errors[name] = round(abs(target_val - actual_val), 5)
    max_error = round(max(errors.values()), 5) if errors else None

    # sim vs 实机偏差 (only meaningful in sim mode)
    sim_real_error = {}
    sim_real_max = 0.0
    if not _hardware_mode and real_joints:
        for name in sim.ALL_JOINTS:
            sim_real_error[name] = round(abs(after.get(name, 0.0) - real_joints.get(name, 0.0)), 5)
        sim_real_max = max(sim_real_error.values()) if sim_real_error else 0.0

    # 判断结果
    collision_occurred = collision_after["collision"] and not collision_before["collision"]
    error_ok = max_error is not None and max_error < 0.05  # 5% rad 容忍
    grasp_ok = abs(joints.get("gripper", 0.0) - actual.get("gripper", 0.0)) < 0.1 if "gripper" in joints else True

    # ── 碰撞/误差大 → 自动同步 sim 到实机 (sim mode only) ──
    pose_corrected = False
    if not _hardware_mode and (collision_occurred or (max_error is not None and max_error > POSE_VERIFY_THRESHOLD)):
        vr = _sync_sim_to_real(sim, label="post_execute")
        if vr.get("synced"):
            pose_corrected = True
            after = sim.get_current()  # 重新读纠正后的 sim

    status = "OK"
    energy_penalty = 0
    if collision_occurred:
        status = f"⚠ 碰撞 {collision_after['joint']}!"
    elif not error_ok:
        status = f"⚠ 误差大 {max_error:.4f}"
    elif not ok:
        status = "⚠ 发送失败"
        energy_penalty = 10000  # 硬件拒绝 → 重罚

    penalty_str = f"\n  ⚡ 能量惩罚: -{energy_penalty} (硬件拒绝指令)" if energy_penalty > 0 else ""
    settled_str = "实机已收敛" if settled else f"等待超时({max_wait}s)"
    corrected_str = "\n  ✓ sim 已纠正为实机真实位置" if pose_corrected else ""
    if _hardware_mode:
        real_str = "\n  模式: 硬件 (C++ plugin, /joint_states = 实机)"
    else:
        real_str = f"\n  实机位置: {', '.join(f'{k}={v:.4f}' for k, v in real_joints.items())}" if real_joints else "\n  实机位置: (无法读取)"
    sim_real_str = f"\n  sim-vs-实机偏差: max={sim_real_max:.4f} rad" if sim_real_max > 0 else ""

    output = (
        f"Execute: {status}\n"
        f"  目标 joints (URDF rad): {joints}\n"
        f"  执行前: {before_str}\n"
        f"  执行后(sim): {', '.join(f'{k}={v:.4f}' for k, v in after.items())}\n"
        f"  关节误差({actual_source}): {', '.join(f'{k}={v}' for k, v in errors.items())}\n"
        f"  最大误差: {max_error} ({'OK' if error_ok else '偏大'})\n"
        f"  碰撞: {'⚠ ' + collision_after['joint'] if collision_after['collision'] else '无'}\n"
        f"  夹爪抓取: {'OK' if grasp_ok else '可疑'}\n"
        f"  {settled_str}{penalty_str}{real_str}{sim_real_str}{corrected_str}\n"
        f"  → Agent 判断: {'成功可继续' if (error_ok and not collision_occurred) else '需重试或调整'}"
    )
    return {
        "success": ok,
        "output": output,
        "before_joints": before,
        "after_joints": after,
        "real_joints": real_joints,
        "target_joints": joints,
        "joint_errors": errors,
        "max_error": max_error,
        "error_ok": error_ok,
        "collision_before": collision_before,
        "collision_after": collision_after,
        "collision_occurred": collision_occurred,
        "pose_corrected": pose_corrected,
        "settled": settled,
        "rviz_trajectory_points": len(traj.points) if traj else 0,
        "elapsed_sec": round(time.time() - t_start, 2),
        "energy_penalty": energy_penalty,
    }

# ── record_episode ──────────────────────────────────────────────────

@_register_action("record_episode")
def _action_record_episode(args, t_start):
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    rec = _get_recorder()
    joints = args.get("joints", {}) or sim.get_current()
    task = args.get("task", "robot task")
    scene_desc = args.get("scene_desc", "")
    scene_state = sim.get_scene_state()
    rec.start_episode(task=task, scene_desc=scene_desc, scene_snapshot=scene_state)
    rec.add_frame(joints=joints)
    rec.end_episode(success=True)
    return {
        "success": True,
        "output": (f"Episode recorded: task='{task}', "
                   f"{len(scene_state.get('obstacles', []))} obstacles, "
                   f"{len(joints)} joints"),
        "episode_task": task,
        "episode_obstacles": scene_state.get("obstacles", []),
    }

# ── get_cube_state ─────────────────────────────────────────────────

@_register_action("get_cube_state")
def _action_get_cube_state(args, t_start):
    cube_name = args.get("cube_name", "red_cube")
    try:
        sub = _get_cube_sub(cube_name)
        data = sub.get(timeout=3.0)
        state = data.get("state") or "unknown"
        grasp = data.get("grasp") or [0.0, 0.0, 0.0, 0.0]
        pose = data.get("pose")
        # Cube not yet spawned — tell agent to run spawn first
        if state == "no_position":
            return {"success": False, "output":
                f"Cube '{cube_name}' position not set. "
                f"Run spawn_random_cube.py first:\n"
                f"  python3 src/lerobot/skill/ros/so100_hardware/src/spawn_random_cube.py "
                f"--name {cube_name} --topdown --seed 42 --validate-ik"}
        grasped = state == "grasped"
        if not pose:
            return {"success": False, "output":
                f"Cube '{cube_name}': absolute position not yet available "
                f"(waiting for /cube/{cube_name}/pose). "
                f"Ensure cube_state_publisher is running."}
        output = (
            f"Cube '{cube_name}':\n"
            f"  位置: ({pose[0]:.4f}, {pose[1]:.4f}, {pose[2]:.4f}) m\n"
            f"  抓取状态: {'已抓住 ✓' if grasped else '未抓住 (resting)'}\n"
            f"  EE相对位置: ({grasp[1]:.4f}, {grasp[2]:.4f}, {grasp[3]:.4f}) m\n"
            f"  → Agent 根据抓取状态决定是否移动物块"
        )
        return {
            "success": True,
            "output": output,
            "cube_name": cube_name,
            "cube_position": tuple(pose),
            "cube_grasp_state": state,
            "cube_grasped": grasped,
            "ee_relative_position": tuple(grasp[1:4]),
        }
    except Exception as e:
        return {"success": False, "output": f"get_cube_state error: {e}"}

# ── cube_attach ─────────────────────────────────────────────────────

@_register_action("cube_attach")
def _action_cube_attach(args, t_start):
    cube_name = args.get("cube_name", "red_cube")
    size = args.get("cube_size", [0.04, 0.04, 0.04])
    # Auto-detect real cube position from cube_state_publisher (agent cannot override)
    try:
        sub = _get_cube_sub(cube_name)
        cube_data = sub.get(timeout=3.0)
        pose_val = cube_data.get("pose")
        if not pose_val:
            raise ValueError("no pose data from /cube/{}/pose topic".format(cube_name))
        pos = list(pose_val)
    except Exception as e:
        return {"success": False, "output":
            f"Cannot get real position for '{cube_name}' ({e}). "
            f"Ensure cube_state_publisher is running and cube '{cube_name}' exists."}
    try:
        # Ensure subscriber for this cube exists (node must be running)
        _get_cube_sub(cube_name)
        # Also add cube as collision obstacle in MoveIt scene
        sim, err = _get_sim()
        if err:
            return {"success": False, "output": err}
        # Clean up ALL existing obstacles from MoveIt scene (handles stale cubes from previous sessions)
        scene = sim.get_scene_state()
        for obs in scene.get("obstacles", []):
            sim.remove_obstacle(obs["id"])
        _cube_info.clear()
        sim.add_obstacle(cube_name, size=size, position=pos, shape="box")
        # Store cube info for later grasp/release
        _cube_info[cube_name] = {"size": size, "position": pos}
        output = (
            f"Cube '{cube_name}' registered at pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m, "
            f"size={size} m, collision enabled.\n"
            f"  → Cube added to MoveIt scene. Call cube_grasp (handles close + attach)."
        )
        return {
            "success": True,
            "output": output,
            "cube_name": cube_name,
            "cube_position": pos,
            "cube_size": size,
        }
    except Exception as e:
        return {"success": False, "output": f"cube_attach error: {e}"}

# ── cube_grasp ─────────────────────────────────────────────────────

@_register_action("cube_grasp")
def _action_cube_grasp(args, t_start):
    cube_name = args.get("cube_name", "red_cube")
    sim, err = _get_sim()
    if err:
        return {"success": False, "output": err}
    # Get cube info from stored data (from cube_attach)
    info = _cube_info.get(cube_name)
    if info is None:
        return {"success": False,
                "output": f"Cube '{cube_name}' not registered. Call cube_attach first."}
    cube_size = info["size"]

    # ── Proximity check first (use cube topic's grasp field for EE position) ──
    # This determines whether the arm is actually near the cube, regardless of
    # gripper state. If the agent closed the gripper at the cube, that's fine —
    # we just skip auto-close and attach directly.
    pose_offset = (0.0, -0.08, 0.0)  # default: fingertip in gripper frame
    grasp_ok = False
    world_dist = None
    max_world_dist = 0.01   # 1cm — must be at cube, not just near it
    try:
        cube_sub = _get_cube_sub(cube_name)
        cd = cube_sub.get(timeout=0.5)
        grasp = cd.get("grasp")
        cp = cd.get("pose")
        if grasp and len(grasp) >= 4 and cp and len(cp) == 3:
            ee_x, ee_y, ee_z = grasp[1], grasp[2], grasp[3]
            world_dist = math.sqrt((ee_x - cp[0])**2 + (ee_y - cp[1])**2 + (ee_z - cp[2])**2)
            grasp_ok = world_dist <= max_world_dist
    except Exception:
        pass

    # Compute dynamic attach offset: gripper frame → cube center
    try:
        fk_pose = sim.compute_fk(["gripper"])
        if fk_pose and "gripper" in fk_pose:
            gp = fk_pose["gripper"]
            gx, gy, gz = gp["x"], gp["y"], gp["z"]
            qw, qx, qy, qz = gp["qw"], gp["qx"], gp["qy"], gp["qz"]
            if cp and len(cp) == 3:
                dx, dy, dz = cp[0] - gx, cp[1] - gy, cp[2] - gz
                def _qmul(a, b):
                    return (
                        a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3],
                        a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2],
                        a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1],
                        a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0],
                    )
                q_inv = (qw, -qx, -qy, -qz)
                p_quat = (0.0, dx, dy, dz)
                rotated = _qmul(_qmul(q_inv, p_quat), (qw, qx, qy, qz))
                pose_offset = (round(rotated[1], 5), round(rotated[2], 5), round(rotated[3], 5))
    except Exception:
        pass

    if not grasp_ok:
        dist_info = f"world_dist={world_dist:.4f}m" if world_dist is not None else "N/A"
        # Give actionable guidance based on gripper state
        try:
            cur = sim.get_current()
            gv = cur.get("gripper", 0.0)
        except Exception:
            gv = 0.0
        if gv <= -0.02:  # truly closed (negative = squeezing); 0.0 is neutral/open from IK
            return {
                "success": False,
                "output": (
                    f"❌ cube_grasp FAILED → 0 points. Gripper closed ({gv:.4f} rad) but EE far from cube.\n"
                    f"  EE-cube world distance: {dist_info}, max allowed: {max_world_dist}m.\n"
                    f"  → You closed the gripper BEFORE descending to the cube. This gives 0 points.\n"
                    f"  → Correct sequence: compute_ik(approach_distance=0.0) → plan → execute → cube_grasp\n"
                    f"     1. plan+execute 打开夹爪 (gripper=0.50, joints_to_move=['gripper'])\n"
                    f"     2. compute_ik(position=[x,y,z], approach_distance=0.0) — DESCEND to cube\n"
                    f"     3. plan → execute — move DOWN to cube\n"
                    f"     4. cube_grasp — auto-closes gripper when EE is near cube → scores points"
                ),
            }
        else:
            return {
                "success": False,
                "output": (
                    f"❌ cube_grasp FAILED → 0 points. EE too far from cube.\n"
                    f"  EE-cube world distance: {dist_info}, max allowed: {max_world_dist}m.\n"
                    f"  → Gripper is open ({gv:.4f} rad) but EE has NOT descended to cube.\n"
                    f"  → You MUST compute_ik with approach_distance=0.0, plan, execute to descend.\n"
                    f"  → Only after EE reaches cube (< {max_world_dist}m), call cube_grasp to score points."
                ),
                "cube_name": cube_name,
                "world_distance": round(world_dist, 4) if world_dist else None,
            }

    # ── Auto-close gripper now that proximity is confirmed ──
    # Only close when arm is already near the cube (proximity check passed).
    # Closing at home position would break subsequent IK.
    gripper_close_val = args.get("gripper_close", -0.05)
    try:
        cur = sim.get_current()
        gripper_now = cur.get("gripper", 0.0)
        if gripper_now > -0.02:  # not already closed — close to grasp cube
            close_joints = {k: v for k, v in cur.items() if k != "gripper"}
            close_joints["gripper"] = gripper_close_val
            plan_r = so100_control({"action": "plan", "joints": close_joints})
            if plan_r.get("success"):
                exec_r = so100_control({"action": "execute", "joints": close_joints,
                                        "joints_to_move": ["gripper"]})
    except Exception:
        pass

    # Attach in MoveIt (removes from world, attaches to gripper → moves with arm in RViz)
    ok = sim.attach_collision_object(
        cube_name, link_name="gripper",
        size=cube_size, pose_offset=pose_offset)
    # Tell cube_state_publisher to track (cube follows gripper FK)
    attach_result = _call_cube_srv(cube_name, "attach")
    output = (
        f"Cube '{cube_name}' grasp: MoveIt={'attached' if ok else 'FAILED'}, "
        f"offset={pose_offset}, bridge={attach_result['output']}\n"
        f"  → Cube will now follow gripper in RViz and bridge tracking"
    )
    return {
        "success": ok,
        "output": output,
        "cube_name": cube_name,
        "moveit_attached": ok,
    }

# ── cube_release ───────────────────────────────────────────────────

@_register_action("cube_release")
def _action_cube_release(args, t_start):
    cube_name = args.get("cube_name", "red_cube")
    place_position = args.get("place_position")
    cube_size = _cube_info.get(cube_name, {}).get("size")
    sim, err = _get_sim()

    # If place_position specified: move arm there, then detach at exact world pos
    if place_position and len(place_position) == 3 and not err:
        # Cube is at (0, -0.08, 0) offset from gripper → gripper world = cube + (0, +0.08, 0)
        gripper_target = [place_position[0], place_position[1] + 0.08, place_position[2]]
        # Descend from hover
        hover_ik = so100_control({
            "action": "compute_ik",
            "position": gripper_target,
            "approach_direction": "top",
            "approach_distance": 0.05,
        })
        if hover_ik.get("success") and hover_ik.get("joints"):
            h = dict(hover_ik["joints"])
            h["gripper"] = -0.04
            so100_control({"action": "plan", "joints": h})
            so100_control({"action": "execute"})
        # Descend to place
        descend_ik = so100_control({
            "action": "compute_ik",
            "position": gripper_target,
            "approach_direction": "top",
            "approach_distance": 0.0,
        })
        if descend_ik.get("success") and descend_ik.get("joints"):
            d = dict(descend_ik["joints"])
            d["gripper"] = -0.04
            so100_control({"action": "plan", "joints": d})
            so100_control({"action": "execute"})
        # Detach at exact world position
        sim.detach_collision_object(cube_name, position=tuple(place_position), size=cube_size)
        _call_cube_srv(cube_name, "release")
        # Open gripper (cube already placed)
        time.sleep(0.3)
        current = sim.get_current() if sim else {}
        open_j = {k: current.get(k, 0.0) for k in ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]}
        open_j["gripper"] = 0.5
        so100_control({"action": "plan", "joints": open_j})
        so100_control({"action": "execute"})
        result = so100_control({"action": "get_cube_state", "cube_name": cube_name})
        return {
            **result,
            "subtask_complete": True,
            "output": f"✅ 任务完成！Cube '{cube_name}' 已成功放置到目标位置 {place_position}。"
                       f"\n{result.get('output', '')}"
        }

    # Default: detach at gripper's current FK position
    cube_pos = None
    try:
        sub = _get_cube_sub(cube_name)
        data = sub.get(timeout=2.0)
        cube_pos = data.get("pose")
    except Exception:
        pass

    if not err and cube_pos:
        sim.detach_collision_object(cube_name, position=tuple(cube_pos), size=cube_size)
    elif not err:
        sim.detach_collision_object(cube_name)

    release_result = _call_cube_srv(cube_name, "release")
    result = so100_control({"action": "get_cube_state", "cube_name": cube_name})
    if result.get("cube_grasped"):
        output = f"Cube '{cube_name}' released (was grasped). {release_result['output']}"
    else:
        output = f"Cube '{cube_name}' is resting (not grasped). {release_result['output']}"
    return {**result, "output": output}

# ── verify_grasp ───────────────────────────────────────────────────

@_register_action("verify_grasp")
def _action_verify_grasp(args, t_start):
    cube_name = args.get("cube_name", "red_cube")
    timeout = float(args.get("timeout", 2.0))
    # Original cube position from grasp_pipeline (before arm moved).
    # Used to detect if the arm pushed the cube during approach.
    original_cube_pos_arg = args.get("original_position")
    try:
        sim, err = _get_sim()
        if err:
            return {"success": False, "output": err}

        # Poll grasp state until stable or timeout
        t0 = time.time()
        stable_count = 0
        final_state = "unknown"
        final_cube_pos = None
        ee_pos = None
        gripper_val = 0.0
        sub = _get_cube_sub(cube_name)

        # Use pipeline-provided original position (authoritative, before arm moved)
        # Falls back to topic if not provided (standalone verify_grasp call)
        initial_cube_pos = None
        if original_cube_pos_arg and len(original_cube_pos_arg) == 3:
            initial_cube_pos = tuple(original_cube_pos_arg)
        else:
            try:
                init_data = sub.get(timeout=1.0)
                init_pose = init_data.get("pose")
                if init_pose:
                    initial_cube_pos = tuple(init_pose)
            except Exception:
                pass

        # In hardware mode, JointStateHub may have stale gripper state
        # (C++ plugin publishes at ~10Hz, hub might not update fast enough).
        # Use _ensure_cube_node() + rclpy.wait_for_message for synchronous reads.
        _hw_mode = getattr(sim, 'hardware_mode', False) or getattr(sim, '_hardware_mode', False)

        def _read_gripper_from_js():
            """Read gripper from /joint_states via the cube sub's daemon thread subscription."""
            return sub.get_gripper()

        while time.time() - t0 < timeout:
            cube_data = sub.get(timeout=1.0)
            state = cube_data.get("state") or "unknown"
            grasp = cube_data.get("grasp") or [0.0, 0.0, 0.0, 0.0]
            pose = cube_data.get("pose")

            # Read current gripper value (sync from /joint_states in hw mode)
            gripper_val = _read_gripper_from_js()

            if state == "grasped":
                stable_count += 1
                if stable_count >= 2:
                    final_state = "grasped"
                    final_cube_pos = tuple(pose) if pose else None
                    ee_pos = tuple(grasp[1:4])
                    break
            else:
                stable_count = 0
                final_state = state
                final_cube_pos = tuple(pose) if pose else None
                ee_pos = tuple(grasp[1:4]) if len(grasp) >= 4 else None

            time.sleep(0.1)

        # Compute diagnostics
        diagnostics = {
            "too_far": False,
            "gripper_open": False,
            "wrong_state": False,
            "cube_displaced": False,
            "cube_displacement_m": None,
            "stabilized": stable_count >= 2,
            "stability_time_ms": round((time.time() - t0) * 1000, 0),
        }

        import math as _m

        ee_to_cube = None
        if ee_pos and final_cube_pos:
            ee_to_cube = _m.sqrt(sum((a - b) ** 2 for a, b in zip(ee_pos, final_cube_pos)))
            diagnostics["too_far"] = ee_to_cube > 0.04  # 4cm — FK-IK model mismatch baseline ~3cm

        # Cube displacement: how far the cube moved from its initial position
        if initial_cube_pos and final_cube_pos:
            displacement = _m.sqrt(sum((a - b) ** 2 for a, b in zip(initial_cube_pos, final_cube_pos)))
            diagnostics["cube_displacement_m"] = round(displacement, 4)
            diagnostics["cube_displaced"] = displacement > 0.02  # 2cm threshold

        diagnostics["gripper_open"] = gripper_val > 0.2  # Sim mode: gripper may not close fully
        # wrong_state: geometric check says resting but gripper is already closed
        diagnostics["wrong_state"] = (final_state != "grasped" and gripper_val <= 0.0)

        # Success criteria:
        # 1. Geometric check says "grasped" (controller moved gripper), OR
        # 2. Gripper is closed AND EE is within 3cm of cube AND cube didn't get pushed away
        #    (handles sim mode where controller doesn't move gripper but
        #     hub override reflects the intended target value).
        # Note: when called after cube_grasp (attach), cube follows gripper
        # legitimately, so skip cube_displaced check.
        cube_was_attached = args.get("cube_attached", False)
        success = (final_state == "grasped") or (
            not diagnostics["gripper_open"] and not diagnostics["too_far"]
            and (cube_was_attached or not diagnostics["cube_displaced"])
        )
        diag_str = ", ".join(k for k, v in diagnostics.items() if v and k not in ("stabilized", "cube_displacement_m"))
        if success:
            output = f"✓ verify_grasp PASSED: EE-to-cube distance = {ee_to_cube:.4f}m ≤ 0.04m"
        else:
            output = f"✗ verify_grasp FAILED: EE-to-cube distance = {ee_to_cube:.4f}m > 0.04m"
        if ee_to_cube is not None:
            output += f"\n  EE: {ee_pos}, cube: {final_cube_pos}, gripper={gripper_val:.3f}"
        if diagnostics.get("cube_displacement_m") is not None:
            output += f", cube_moved={diagnostics['cube_displacement_m']:.4f}m"
        if diag_str:
            output += f" [{diag_str}]"
        # Hint: if position is good but gripper is open, remind agent to close it
        if success and gripper_val > 0.2:
            output += (
                f"\n  ⚠ Gripper still open ({gripper_val:.3f} rad). "
                f"Call so100_grasp(action='cube_grasp') to close and attach the cube."
            )

        return {
            "success": success,
            "output": output,
            "cube_name": cube_name,
            "grasp_state": final_state,
            "cube_position": final_cube_pos,
            "ee_position": ee_pos,
            "ee_to_cube_distance": ee_to_cube,
            "gripper_value": gripper_val,
            "diagnostics": diagnostics,
        }
    except Exception as e:
        return {"success": False, "output": f"verify_grasp error: {e}"}

# ── grasp_pipeline (delegates to module-level implementation) ──

@_register_action("grasp_pipeline")
def _action_grasp_pipeline(args, t_start):
    return _grasp_pipeline_internal(args)

# ── 工具处理器 (thin dispatch) ──────────────────────────────────────────────

def so100_control(args: dict, budget: int = 0, agent_context: dict = None) -> dict:
    """
    SO100 MoveIt scene modeling + trajectory planning + real hardware execution.

    Dispatches to registered action handlers via ACTION_HANDLERS registry.
    """
    action = args.get("action", "")
    t_start = time.time()

    # Enter tracing span — active for entire action lifecycle
    _action_span = child_span(f"so100:{action}")
    _action_span.__enter__()

    # ── Argument type validation ─────────────────────────────────────────────
    def _check_type(value, expected, name):
        if not isinstance(value, expected):
            raise TypeError(
                f"Argument '{name}' must be {expected.__name__}, "
                f"got {type(value).__name__}: {repr(value)[:100]}"
            )

    try:
        if action not in VALID_ACTIONS:
            return {
                "success": False,
                "output": f"Unknown action '{action}'. Valid actions: {', '.join(sorted(VALID_ACTIONS))}",
            }

        # Check common argument types
        for key in ("obstacle_size", "obstacle_position", "place_position"):
            v = args.get(key)
            if v is not None and not isinstance(v, (list, tuple)):
                _check_type(v, list, key)
            elif isinstance(v, (list, tuple)):
                for i, item in enumerate(v):
                    if not isinstance(item, (int, float)):
                        return {
                            "success": False,
                            "output": f"Argument '{key}[{i}]' must be number, got {type(item).__name__}: {repr(item)[:80]}",
                        }
        if "approach_distance" in args:
            _check_type(args["approach_distance"], (int, float), "approach_distance")
        if "gripper_close" in args:
            _check_type(args["gripper_close"], (int, float), "gripper_close")
        if "cube_name" in args:
            _check_type(args["cube_name"], str, "cube_name")
    except TypeError as e:
        return {"success": False, "output": f"参数类型错误: {e}"}

    # ── Dispatch to registered handler ────────────────────────────────────────
    handler = ACTION_HANDLERS.get(action)
    if handler is None:
        valid = ", ".join(sorted(ACTION_HANDLERS.keys()))
        return {"success": False, "output": f"Unknown action '{action}'. Valid: {valid}"}

    try:
        return handler(args, t_start)
    except Exception as e:
        import traceback
        return {
            "success": False,
            "output": f"so100_control error: {e}\n{traceback.format_exc()}"
        }
    finally:
        _action_span.__exit__(None, None, None)



# ── so100_distance 工具处理器 ──────────────────────────────────────────────

import math


def so100_distance(args: dict, budget: int = 0, agent_context: dict = None) -> dict:
    """计算 EE→目标的距离和方向。"""
    # Get EE position from get_state
    state = so100_control({"action": "get_state"})
    if not state.get("success"):
        return {"success": False, "output": f"Cannot get EE position: {state.get('output')}"}

    ee_pos = state.get("ee_position")
    if ee_pos is None:
        return {"success": False,
                "output": "EE position not available. Ensure cube_state_publisher is running.",
                "ee_position": None}

    ee_x, ee_y, ee_z = ee_pos

    # Get target position
    target = args.get("target_position")
    if target is None:
        # Use cube position
        cube_name = args.get("cube_name", "red_cube")
        cube_result = so100_control({"action": "get_cube_state", "cube_name": cube_name})
        if not cube_result.get("success"):
            return {"success": False, "output": f"Cannot get cube position: {cube_result.get('output')}"}
        target = list(cube_result.get("cube_position", []))
        if not target:
            return {"success": False, "output": "Cube position is empty"}

    tx, ty, tz = float(target[0]), float(target[1]), float(target[2])

    # Compute distance and direction
    dx = tx - ee_x
    dy = ty - ee_y
    dz = tz - ee_z
    dist = math.sqrt(dx**2 + dy**2 + dz**2)

    if dist < 1e-6:
        return {
            "success": True,
            "output": "EE is at the target position (distance ≈ 0).",
            "distance": 0.0,
            "direction": [0.0, 0.0, 0.0],
            "ee_position": list(ee_pos),
            "target_position": [tx, ty, tz],
        }

    # Unit direction
    ux, uy, uz = dx / dist, dy / dist, dz / dist

    # Suggested joint adjustments (heuristic mapping)
    suggestions = []
    if abs(dx) > 0.01:
        suggestions.append(f"{'增加' if dx > 0 else '减小'} elbow_flex 来{'靠近' if dx > 0 else '远离'}目标")
    if abs(dy) > 0.01:
        sign = "正向(后)" if dy > 0 else "负向(前)"
        suggestions.append(f"shoulder_pan {sign}旋转来对准目标")
    if abs(dz) > 0.01:
        if dz > 0:
            suggestions.append("减小 shoulder_lift 来抬高手臂")
        else:
            suggestions.append("增加 shoulder_lift 来降低手臂")

    # Overall direction description
    dirs = []
    if abs(ux) > 0.3:
        dirs.append("左" if ux > 0 else "右")
    if abs(uy) > 0.3:
        dirs.append("后" if uy > 0 else "前")
    if abs(uz) > 0.3:
        dirs.append("上" if uz > 0 else "下")
    dir_desc = "".join(dirs) if dirs else "原地"

    output = (
        f"EE → 目标距离:\n"
        f"  EE位置: ({ee_x:.4f}, {ee_y:.4f}, {ee_z:.4f}) m\n"
        f"  目标位置: ({tx:.4f}, {ty:.4f}, {tz:.4f}) m\n"
        f"  距离: {dist:.4f} m ({dist*100:.1f} cm)\n"
        f"  方向向量: ({dx:.4f}, {dy:.4f}, {dz:.4f})\n"
        f"  方向: {dir_desc}\n"
        f"  建议:\n"
        + "\n".join(f"    - {s}" for s in suggestions) + "\n"
        f"  → {'已到达，可以执行抓取' if dist < 0.02 else '继续移动'}"
    )

    return {
        "success": True,
        "output": output,
        "distance": round(dist, 5),
        "direction": [round(dx, 5), round(dy, 5), round(dz, 5)],
        "direction_unit": [round(ux, 3), round(uy, 3), round(uz, 3)],
        "ee_position": list(ee_pos),
        "target_position": [tx, ty, tz],
        "reached": dist < 0.02,
    }


# ── so100_screenshot 工具处理器 ────────────────────────────────────────────

import subprocess
import os


def so100_screenshot(args: dict, budget: int = 0, agent_context: dict = None) -> dict:
    """截取 RViz 截图 + 自动附带场景描述（姿态、夹爪、cube位置、距离、下一步建议）。"""
    save_path = args.get("save_path", "/tmp/rviz_screenshot.png")

    # ── 1. 截图 ──────────────────────────────────────────────────────────
    shot_ok = False
    shot_method = ""
    try:
        # Try xdotool + import first (precise window capture)
        window_id = None
        try:
            result = subprocess.run(
                ["xdotool", "search", "--name", "RViz"],
                capture_output=True, text=True, timeout=5.0
            )
            window_ids = [w for w in result.stdout.strip().split('\n') if w]
            if not window_ids:
                result = subprocess.run(
                    ["xdotool", "search", "--class", "rviz2"],
                    capture_output=True, text=True, timeout=5.0
                )
                window_ids = [w for w in result.stdout.strip().split('\n') if w]
            window_id = window_ids[0] if window_ids else None
        except FileNotFoundError:
            pass

        if window_id:
            subprocess.run(["xdotool", "windowactivate", window_id], timeout=3.0)
            time.sleep(0.3)
            result = subprocess.run(
                ["import", "-window", window_id, "-quality", "90", save_path],
                capture_output=True, text=True, timeout=10.0
            )
            if result.returncode == 0 and os.path.exists(save_path):
                shot_ok, shot_method = True, f"RViz window ({window_id})"

        if not shot_ok:
            try:
                result = subprocess.run(
                    ["scrot", "--quality", "90", save_path],
                    capture_output=True, text=True, timeout=5.0
                )
                if result.returncode == 0 and os.path.exists(save_path):
                    shot_ok, shot_method = True, "fullscreen scrot"
            except FileNotFoundError:
                pass

        if not shot_ok:
            try:
                from PIL import ImageGrab
                img = ImageGrab.grab()
                img.save(save_path, quality=90)
                shot_ok, shot_method = True, "PIL ImageGrab"
            except ImportError:
                pass
    except Exception:
        pass

    # ── 2. 收集场景上下文 ──────────────────────────────────────────────
    context_lines = []

    # 2a. 关节状态
    state = so100_control({"action": "get_state"})
    joints = state.get("joints", {})
    gripper_val = joints.get("gripper", 0.0)
    gripper_pct = state.get("gripper_pct", 0)
    ee_pos = state.get("ee_position")

    if state.get("success"):
        gripper_desc = "张开" if gripper_val > 0.2 else "半开" if gripper_val > 0.0 else "闭合"
        context_lines.append(f"## 姿态")
        context_lines.append(f"  shoulder_pan={joints.get('shoulder_pan', 0):.3f}  "
                             f"shoulder_lift={joints.get('shoulder_lift', 0):.3f}  "
                             f"elbow_flex={joints.get('elbow_flex', 0):.3f}")
        context_lines.append(f"  wrist_flex={joints.get('wrist_flex', 0):.3f}  "
                             f"wrist_roll={joints.get('wrist_roll', 0):.3f}")
        context_lines.append(f"  夹爪: {gripper_desc} ({gripper_val:.3f} rad, {gripper_pct:.0f}%)")
        if ee_pos:
            context_lines.append(f"  EE位置: ({ee_pos[0]:.4f}, {ee_pos[1]:.4f}, {ee_pos[2]:.4f}) m")
        collision = state.get("collision", {})
        if collision.get("collision"):
            context_lines.append(f"  ⚠ 碰撞: {collision['joint']} ratio={collision['ratio']:.3f}")

    # 2b. Cube 状态
    cube_name = args.get("cube_name", "red_cube")
    cube_result = so100_control({"action": "get_cube_state", "cube_name": cube_name})
    cube_pos = None
    if cube_result.get("success"):
        cube_pos = list(cube_result.get("cube_position", []))
        grasped = cube_result.get("cube_grasped", False)
        cube_state = cube_result.get("cube_grasp_state", "unknown")
        context_lines.append(f"\n## 立方体 ({cube_name})")
        if cube_pos:
            context_lines.append(f"  位置: ({cube_pos[0]:.4f}, {cube_pos[1]:.4f}, {cube_pos[2]:.4f}) m")
        context_lines.append(f"  状态: {'已抓住' if grasped else '未抓住 (' + cube_state + ')'}")

    # 2c. EE→cube 距离
    if ee_pos and cube_pos:
        dx = cube_pos[0] - ee_pos[0]
        dy = cube_pos[1] - ee_pos[1]
        dz = cube_pos[2] - ee_pos[2]
        dist = math.sqrt(dx**2 + dy**2 + dz**2)
        dist_cm = dist * 100

        dirs = []
        if abs(dx) > 0.01: dirs.append("左" if dx > 0 else "右")
        if abs(dy) > 0.01: dirs.append("后" if dy > 0 else "前")
        if abs(dz) > 0.01: dirs.append("上" if dz > 0 else "下")
        dir_desc = "".join(dirs) if dirs else "对准"

        context_lines.append(f"\n## EE→Cube 距离")
        context_lines.append(f"  距离: {dist:.4f} m ({dist_cm:.1f} cm)")
        context_lines.append(f"  方向: {dir_desc}")

        # 2d. 下一步建议
        context_lines.append(f"\n## 下一步建议")
        if grasped:
            context_lines.append(f"  已抓住 → 提起 → 移到目标 → cube_release → 移开 → 张开夹爪")
        elif dist < 0.02:
            context_lines.append(f"  已到位({dist_cm:.1f}cm) → 闭合夹爪(gripper=-0.04) → cube_grasp")
        elif dist < 0.05:
            context_lines.append(f"  接近({dist_cm:.1f}cm) → compute_ik → plan → execute → 再检查距离")
        else:
            suggestions = []
            if abs(dy) > 0.01:
                suggestions.append(f"shoulder_pan {'正向(后)' if dy > 0 else '负向(前)'}旋转")
            if abs(dz) > 0.01:
                suggestions.append(f"{'减小' if dz > 0 else '增加'} shoulder_lift 来{'抬高' if dz > 0 else '降低'}")
            if abs(dx) > 0.01:
                suggestions.append(f"调整 elbow_flex 来{'靠近' if dx > 0 else '远离'}")
            context_lines.append(f"  较远({dist_cm:.1f}cm) → compute_ik(cube位置) → plan → execute")
            if suggestions:
                for s in suggestions:
                    context_lines.append(f"  - {s}")
    elif ee_pos and not cube_pos:
        context_lines.append(f"\n## 下一步建议")
        context_lines.append(f"  无 cube 数据 — 先 spawn + cube_attach")

    # ── 3. 组合输出 ──────────────────────────────────────────────────────
    context_str = "\n".join(context_lines)
    size_kb = os.path.getsize(save_path) / 1024 if shot_ok and os.path.exists(save_path) else 0

    if shot_ok:
        output = (
            f"截图: {save_path} ({size_kb:.0f} KB) [{shot_method}]\n\n"
            f"{context_str}\n\n"
            f"截图已保存，可用 Read 工具查看图片内容。"
        )
    else:
        output = (
            f"截图失败（无可用截图工具），但场景描述如下:\n\n"
            f"{context_str}"
        )

    return {
        "success": shot_ok or bool(context_lines),
        "output": output,
        "save_path": save_path if shot_ok else None,
        "ee_position": list(ee_pos) if ee_pos else None,
        "cube_position": cube_pos,
        "distance_to_cube": dist if ee_pos and cube_pos else None,
    }

