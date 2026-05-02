"""SO100 robot plugin — tool definitions, handlers, verification, procedures.

Registers all SO100/robot-related functionality with the agent framework.
Loaded via Config.PLUGINS, disabled by setting PLUGINS="".
"""

import os
import sys
import json
import time
from typing import Dict, Any

# ── SO100 imports ──────────────────────────────────────────────────────────

_BASE = os.path.dirname(os.path.abspath(__file__))
_ROS_SRC = os.path.abspath(os.path.join(_BASE, "..", "..", "ros", "so100_hardware", "src"))
try:
    if _ROS_SRC not in sys.path:
        sys.path.insert(0, _ROS_SRC)
    from trace_context import Span
except ImportError:
    Span = None

from so100_tools import so100_control as _so100_control_impl
from so100_tools import so100_distance as _so100_distance_impl
from so100_tools import so100_screenshot as _so100_screenshot_impl
from so100_tools import _so100_skill as _so100_skill_impl
from so100_tools import (SO100_SENSE_TOOL, SO100_MOVE_TOOL, SO100_GRASP_TOOL,
                          SO100_SCENE_TOOL, SO100_VERIFY_TOOL,
                          SO100_SKILL_TOOL,
                          SO100_DISTANCE_TOOL, SO100_SCREENSHOT_TOOL,
                          SENSE_ACTIONS, MOVE_ACTIONS, GRASP_ACTIONS,
                          SCENE_ACTIONS, VERIFY_ACTIONS, SKILL_ACTIONS,
                          VERIFY_REGISTRY)
from verify_tools import verify_grasp, VERIFY_GRASP_TOOL
from config import Config


# ── Helpers ────────────────────────────────────────────────────────────────

def _get_energy_mgr(agent_context: dict):
    """从 agent_context 中提取能量管理器"""
    parent = agent_context.get("parent_agent") if agent_context else None
    return parent.energy_manager if parent else None


# ── Audit decorator ────────────────────────────────────────────────────────

def audit_verified(handler):
    """装饰器：将校验工具接入审计模块。"""
    def wrapper(args: dict, budget: int, agent_context: dict = None) -> dict:
        result = handler(args, budget, agent_context)
        if isinstance(result, dict) and "verified" in result and result["verified"] is False:
            parent = (agent_context or {}).get("parent_agent")
            if parent is not None and hasattr(parent, "_verify_feedback"):
                details = result.get("details", {})
                parent._verify_feedback.append(
                    f"[系统自动驳回] {handler.__name__} 校验失败 (verified=false)。"
                    f" details={json.dumps(details, ensure_ascii=False)}。"
                    f"请根据 details 数据调整后重试。"
                )
        return result
    wrapper.__name__ = handler.__name__
    return wrapper


# ── Tool Handlers ──────────────────────────────────────────────────────────

def _so100_sense(args: dict, budget: int, agent_context: dict = None) -> dict:
    action = args.get("action", "")
    if action not in SENSE_ACTIONS:
        return {"success": False, "output": f"Unknown sense action '{action}'. Valid: {', '.join(sorted(SENSE_ACTIONS))}"}
    return _so100_dispatch(args, budget, agent_context)


def _so100_move(args: dict, budget: int, agent_context: dict = None) -> dict:
    action = args.get("action", "")
    if action not in MOVE_ACTIONS:
        return {"success": False, "output": f"Unknown move action '{action}'. Valid: {', '.join(sorted(MOVE_ACTIONS))}"}
    return _so100_dispatch(args, budget, agent_context)


def _so100_grasp(args: dict, budget: int, agent_context: dict = None) -> dict:
    action = args.get("action", "")
    if action not in GRASP_ACTIONS:
        return {"success": False, "output": f"Unknown grasp action '{action}'. Valid: {', '.join(sorted(GRASP_ACTIONS))}"}
    return _so100_dispatch(args, budget, agent_context)


def _so100_scene(args: dict, budget: int, agent_context: dict = None) -> dict:
    action = args.get("action", "")
    if action not in SCENE_ACTIONS:
        return {"success": False, "output": f"Unknown scene action '{action}'. Valid: {', '.join(sorted(SCENE_ACTIONS))}"}
    return _so100_dispatch(args, budget, agent_context)


def _so100_skill(args: dict, budget: int, agent_context: dict = None) -> dict:
    action = args.get("action", "")
    if action not in SKILL_ACTIONS:
        return {"success": False, "output": f"Unknown skill action '{action}'. Valid: {', '.join(sorted(SKILL_ACTIONS))}"}
    try:
        result = _so100_skill_impl(args, agent_context or {})
        output = result.get("output", str(result))
        if len(output) > budget:
            output = output[:budget] + f"\n... [output truncated, budget={budget}]"
        return {"success": result.get("success", False), "output": output}
    except Exception as e:
        return {"success": False, "output": f"so100_skill error: {e}"}


def _so100_verify(args: dict, budget: int, agent_context: dict = None) -> dict:
    action = args.get("action", "")
    if action not in VERIFY_ACTIONS:
        return {"success": False, "output": f"Unknown verify action '{action}'. Valid: {', '.join(sorted(VERIFY_ACTIONS))}"}
    return _so100_dispatch(args, budget, agent_context)


def _so100_dispatch(args: dict, budget: int, agent_context: dict = None) -> dict:
    try:
        result = _so100_control_impl(args)
        output = result.get("output", str(result))
        if len(output) > budget:
            output = output[:budget] + f"\n... [output truncated, budget={budget}]"

        energy_penalty = result.get("energy_penalty", 0)
        if energy_penalty > 0:
            em = _get_energy_mgr(agent_context or {})
            if em:
                em.charge(energy_penalty, check=False)
                em.spend(energy_penalty)
                print(f"  [Energy] -{energy_penalty} penalty (collision/IK fail)")

        return {"success": result.get("success", False), "output": output}
    except Exception as e:
        return {"success": False, "output": f"so100 error: {e}"}


def _so100_distance(args: dict, budget: int, agent_context: dict = None) -> dict:
    try:
        result = _so100_distance_impl(args)
        output = result.get("output", str(result))
        if len(output) > budget:
            output = output[:budget] + f"\n... [output truncated, budget={budget}]"
        return {"success": result.get("success", False), "output": output}
    except Exception as e:
        return {"success": False, "output": f"so100_distance error: {e}"}


def _so100_screenshot(args: dict, budget: int, agent_context: dict = None) -> dict:
    try:
        result = _so100_screenshot_impl(args)
        output = result.get("output", str(result))
        if len(output) > budget:
            output = output[:budget] + f"\n... [output truncated, budget={budget}]"
        return {"success": result.get("success", False), "output": output,
                "save_path": result.get("save_path")}
    except Exception as e:
        return {"success": False, "output": f"so100_screenshot error: {e}"}


@audit_verified
def _verify_grasp_handler(args: dict, budget: int, agent_context: dict = None) -> dict:
    try:
        result = verify_grasp(args, budget, agent_context)
        output = result.get("output", str(result))
        if len(output) > budget:
            output = output[:budget] + f"\n... [output truncated, budget={budget}]"
        return {"success": result.get("success", True), "output": output,
                "verified": result.get("verified", False),
                "details": result.get("details", {})}
    except Exception as e:
        return {"success": False, "output": f"verify_grasp error: {e}"}


# ── Verification wrapper ──────────────────────────────────────────────────

_VERIFY_TOOLS = {"so100_sense", "so100_move", "so100_grasp", "so100_scene", "so100_skill"}
_event_bus = None  # set by on_agent_init


def _run_with_verify(name: str, args: dict, budget: int,
                     agent_context: dict, handler) -> dict:
    """Execute a so100 tool, then automatically run verification if registered."""
    result = handler(args, budget, agent_context or {})

    action = args.get("action", "")
    verify_action = VERIFY_REGISTRY.get(action)
    if verify_action is None:
        return result

    try:
        verify_result = _so100_verify({**args, "action": verify_action}, budget, agent_context or {})
    except Exception as e:
        verify_result = {"success": False, "error": str(e)}

    verify_success = verify_result.get("success", False)

    if _event_bus:
        _event_bus.emit("verification", {
            "tool_name": name,
            "action": action,
            "verify_action": verify_action,
            "success": verify_success,
            "details": verify_result,
        })

    status_str = "成功" if verify_success else "失败"
    details_str = verify_result.get("output", "")
    verify_text = f"[框架验证] {verify_action}: {status_str}"
    if details_str:
        verify_text += f"\n{details_str}"

    parent = (agent_context or {}).get("parent_agent")
    if parent is not None:
        parent._pending_verify_feedback = verify_text

    return result


# ── IK candidate settlement ───────────────────────────────────────────────

def _ik_positions_settle(result, em):
    if not em or not isinstance(result, dict):
        return
    total = result.get("candidates_total", 0)
    if total <= 1:
        return

    base_cost = Config.TOOL_ENERGY_COST
    extra_deduction = base_cost * 2
    em.charge(extra_deduction, check=False)
    em.spend(extra_deduction)
    print(f"  [Energy] IK候选队列 {total} 个位置，扣费 ×3 = {base_cost * 3:.0f}E")

    if not result.get("success"):
        return
    idx = result.get("candidates_tried", 0)
    reward_table = {1: 3.0, 2: 2.0, 3: 1.0}
    pct = reward_table.get(idx, 0.0)
    if pct <= 0:
        return
    call_cost = base_cost * 3
    reward = call_cost * pct
    em.credit(reward)
    em.expand_budget(reward)
    print(f"  [Energy] 候选 #{idx}/{total} 命中！奖励 +{reward:.0f}E ({pct:.0f}×费用{call_cost:.0f}E)")


# ── SO100 verification for TaskVerifier ────────────────────────────────────

def _verify_so100(agent, subtask_desc: str, result_text: str) -> dict:
    """SO100 任务验证：检查 verify_grasp 结果或自动调用。"""
    for tc in reversed(agent._current_tool_calls):
        if tc.get("tool") == "verify_grasp":
            verified = tc.get("verified", False)
            if tc.get("success") and verified:
                return {
                    "verified": True,
                    "reason": "verify_grasp PASSED (agent-initiated)",
                    "feedback": "",
                    "severity": "pass",
                }
            else:
                return {
                    "verified": False,
                    "reason": "verify_grasp FAILED",
                    "feedback": ("[系统复盘] verify_grasp 未通过。检查：EE 是否到达 cube？"
                                 "gripper 是否闭合？cube 是否附着？"),
                    "severity": "fail",
                }

    try:
        result = verify_grasp({"cube_name": "red_cube"}, budget=0, agent_context=None)
        verified = result.get("verified", False)
        if verified:
            return {
                "verified": True,
                "reason": "verify_grasp PASSED (auto)",
                "feedback": "",
                "severity": "pass",
            }
        else:
            return {
                "verified": False,
                "reason": f"verify_grasp FAILED (auto): {result.get('output', '')[:100]}",
                "feedback": ("[系统复盘] 自动验证未通过。机械臂可能未到达 cube 或未完成抓取。"
                             "请确认：1) approach_distance=0.0 已执行 2) gripper 已闭合 3) cube_grasp 已调用"),
                "severity": "fail",
            }
    except Exception:
        from task_verifier import TaskVerifier
        tv = TaskVerifier(agent)
        return tv._verify_default(subtask_desc, result_text)


# ══════════════════════════════════════════════════════════════════════════
# Plugin API — called by agent.py
# ══════════════════════════════════════════════════════════════════════════

def get_tool_definitions() -> list:
    return [
        SO100_SENSE_TOOL,
        SO100_MOVE_TOOL,
        SO100_GRASP_TOOL,
        SO100_SCENE_TOOL,
        SO100_SKILL_TOOL,
        SO100_DISTANCE_TOOL,
        SO100_SCREENSHOT_TOOL,
        VERIFY_GRASP_TOOL,
    ]


def get_tool_handlers() -> dict:
    """Return handlers dict. Verification-eligible tools are wrapped."""
    raw = {
        "so100_sense": _so100_sense,
        "so100_move": _so100_move,
        "so100_grasp": _so100_grasp,
        "so100_scene": _so100_scene,
        "so100_skill": _so100_skill,
        "so100_verify": _so100_verify,
        "so100_distance": _so100_distance,
        "so100_screenshot": _so100_screenshot,
        "verify_grasp": _verify_grasp_handler,
    }

    wrapped = {}
    for name, handler in raw.items():
        if name in _VERIFY_TOOLS:
            def make_wrapper(n, h):
                def w(args, budget, agent_context=None):
                    return _run_with_verify(n, args, budget, agent_context or {}, h)
                return w
            wrapped[name] = make_wrapper(name, handler)
        else:
            wrapped[name] = handler
    return wrapped


def get_cache_rules() -> set:
    return {"so100_"}


def get_platform_prompt_fragments() -> list:
    return [
        "涉及抓取/放置任务时，最终总结必须包含立方体初始位置和最终位置，"
        "格式如：立方体已成功放置。初始位置(x, y, z)，最终位置(x, y, z)。",
    ]


def on_agent_init(agent, event_bus):
    """Subscribe to verification events and register SO100 verifier."""
    global _event_bus
    _event_bus = event_bus

    def on_verification(event: dict):
        if not event.get("success", False):
            em = agent.energy_manager
            if em:
                penalty = 0.05
                em.charge(penalty, check=False)
                em.spend(penalty)
                print(f"  [Energy] verification failed: -{penalty} penalty")

    event_bus.subscribe("verification", on_verification)

    # Register SO100 verifier into TaskVerifier
    from task_verifier import register_category, register_verifier
    so100_tools = ["so100_sense", "so100_move", "so100_grasp", "so100_scene",
                   "so100_skill", "so100_distance", "so100_screenshot", "verify_grasp"]
    register_category("so100", so100_tools)
    register_verifier("so100", _verify_so100)


def on_run_start(agent, task):
    """Initialize trace span for distributed tracing."""
    _root_span = Span(f"task:{task[:60]}") if Span else None
    if _root_span:
        _root_span.__enter__()
        agent._plugin_root_span = _root_span


def on_tool_executed(agent, tool_name, result):
    """IK candidate position energy settlement."""
    if tool_name == "so100_move" and isinstance(result, dict) and result.get("candidates_total", 0) > 1:
        _ik_positions_settle(result, agent.energy_manager)


def on_subtask_loop(agent, sub_idx):
    """Inject pending verification feedback."""
    if agent._pending_verify_feedback:
        from agent import StackFrame
        agent.stack.append(StackFrame("verification", agent._pending_verify_feedback, level=0))
    agent._pending_verify_feedback = ""


def inject_procedure_template(agent, task):
    """Match task keywords and inject built-in procedure template."""
    from so100_tools import PROCEDURES
    for name, proc in PROCEDURES.items():
        template = proc.get("skill_template", [])
        pattern = proc.get("task_pattern", "")
        keywords = [k.strip() for k in pattern.split(",") if k.strip()]
        if any(kw.lower() in task.lower() for kw in keywords) and template:
            from agent import StackFrame
            lines = [f"## Skill Hint: {name}"]
            for step in template:
                tool = step.get("tool", "")
                action = step.get("action", "")
                hint = step.get("hint", "")
                lines.append(f"  {step.get('step', '?')}. {tool}(action=\"{action}\") — {hint}")
            hint_text = "\n".join(lines)
            agent.stack.append(StackFrame("skill_hint", hint_text, level=0))
            print(f"  [Procedure] injected template for '{name}'")
            break


def check_procedure_fallback(agent, task, consecutive_failures) -> dict | None:
    """Execute built-in procedure when LLM fails repeatedly."""
    from so100_tools import PROCEDURES
    for name, proc in PROCEDURES.items():
        template = proc.get("skill_template", [])
        max_retries = proc.get("max_retries", 3)
        pattern = proc.get("task_pattern", "")
        keywords = [k.strip() for k in pattern.split(",") if k.strip()]
        if (consecutive_failures >= max_retries and
                any(kw.lower() in task.lower() for kw in keywords)):
            print(f"  [Procedure] {consecutive_failures} failures, invoking '{name}' fallback")
            func = proc.get("func")
            if func:
                try:
                    result = func({})
                    result_str = result.get("output", str(result)) if isinstance(result, dict) else str(result)
                    agent._pending_verify_feedback = (
                        f"[内置流程] '{name}' 自动执行完成\n"
                        f"结果: {result_str}\n"
                        f"请观察此流程，未来可以自己逐步执行。"
                    )
                    return result
                except Exception as e:
                    print(f"  [Procedure] fallback error: {e}")
    return None
