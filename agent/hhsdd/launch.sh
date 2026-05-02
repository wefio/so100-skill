#!/usr/bin/env bash
# ╔══════════════════════════════════════════════════════════════════════╗
# ║  SO100 Robot Launcher                                             ║
# ║                                                                    ║
# ║  一键启动/调试脚本。支持交互菜单和命令行参数两种模式。              ║
# ║  同时作为 AI 调试的参考文档——注释中包含架构说明和调试指引。        ║
# ╚══════════════════════════════════════════════════════════════════════╝
#
# ── AI 调试速查 ──────────────────────────────────────────────────────────
#
# 本文件是 SO100 机械臂项目的启动入口。AI 调试时关注以下要点：
#
# 【架构概览】
#   so100_hardware.launch.py  启动整个 ROS 栈：
#     ├─ ros2_control_node     关节控制器（sim=mock_components / hw=C++ plugin）
#     ├─ move_group            MoveIt2 运动规划（OMPL）
#     ├─ robot_state_publisher 发布 TF 变换
#     ├─ joint_state_broadcaster  发布 /joint_states
#     ├─ so100_controller      JointTrajectoryController
#     └─ so100_hardware_bridge Python bridge（仅 hw 模式启动）
#         通过 unix socket (/tmp/so100_hardware.sock) 与 C++ plugin 通信
#         管理 lerobot Motors、碰撞检测、cube state publisher
#
# 【两种模式】
#   sim 模式 (use_hardware:=false):
#     - mock_components 模拟关节运动，不需要实机
#     - 夹爪不走 /joint_states，靠 JointStateHub TTL 覆写
#     - 适合快速测试 IK/plan/grasp 逻辑
#
#   hw 模式 (use_hardware:=true):
#     - C++ hardware interface 通过 bridge 串口通信
#     - /joint_states 反映实机真实位置
#     - 需要串口设备（/dev/ttyACM*），bridge 自动启动
#     - launch 默认端口 /dev/ttyACM2 是错的，必须传 port:=/dev/ttyACM1
#
# 【关键文件位置】
#   so100_tools.py            Agent 工具函数（IK/plan/execute/grasp_pipeline）
#   agent.py                  分层 agent 主程序
#   cube_state_publisher.py   立方体状态发布 + 几何抓取判定
#   spawn_random_cube.py      生成虚拟立方体（注册坐标，非实体）
#   sim_executor.py           MoveIt/SimExecutor 封装
#
# 【常见问题排查】
#   - /joint_states 全零 → bridge 没连上或串口不对（hw 模式）
#   - IK 全失败 → arm 在限位边缘（home 位 shoulder_lift=0 是限位），
#                 用安全 home（shoulder_lift=0.3）
#   - cube_state 显示 grasped 但没抓 → arm 离 cube 坐标太近，
#                 几何检测基于 EE-cube 距离，不是物理接触
#   - cube_grasp 失败 → 检查 cube topic 的 grasp 数据是否在发布
#   - SIGABRT 退出 → 已通过 atexit + os._exit(0) 修复，不应再出现
#   - verify_pose -0.05 → 已修复（agent.py dict 展开顺序）
#
# 【调试命令】
#   ./launch.sh --status    快速查看节点/joint/cube 状态
#   ./launch.sh --debug     完整诊断 dump（AI 友好格式）
#   ./launch.sh --stop      杀全部 ROS 进程
#
# 【重要坐标 — RViz 坐标系】
#   SO100 臂展约 0.35m。底座在原点，home 位夹爪指向 -Y（前方），+X = 左。
#   安全抓取区域（前方半球，需 IK 表双验证 grasp+pre-grasp）：
#     X:  0.03 ~ 0.30 m   (左，home 位 arm 左侧)
#     Y: -0.30 ~ -0.03 m   (前，arm 正前方)
#     Z:  0.03 ~ 0.24 m   (高，台面以上)
#   推荐测试位置：(0.12, -0.03, 0.06) — IK 表 top-down grasp+pre-grasp 可达
#   避免太近底座（|Y|<0.03 臂够不到自己脚下）和太远（dist>0.30m）
#
# ── End AI 调试速查 ──────────────────────────────────────────────────────

set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# 从 agent/hhsdd 上溯到 lerobot 根目录（5级：hhsdd/agent/skill/lerobot/src/lerobot）
LEROBOT_DIR="$(cd "$SCRIPT_DIR/../../../../.." && pwd)"
ROS_SETUP="/opt/ros/humble/setup.bash"
INSTALL_SETUP="$LEROBOT_DIR/src/lerobot/skill/ros/install/setup.bash"

# ── Colors ──
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'
BOLD='\033[1m'; NC='\033[0m'

msg()  { echo -e "${GREEN}[launch]${NC} $*"; }
warn() { echo -e "${YELLOW}[warn]${NC} $*"; }
err()  { echo -e "${RED}[error]${NC} $*"; }

# ── Defaults ──
MODE=""           # sim | hw（空则进交互菜单）
HW_PORT=""        # 串口，hw 模式自动检测
CUBE_X=0.15; CUBE_Y=-0.12; CUBE_Z=0.06   # 默认立方体位置（IK 表验证 top-down 可达）
PLACE_X=""; PLACE_Y=""; PLACE_Z=""        # 放置目标（空=不放，"auto"=从cube自动推算）
AGENT_TASK=""     # agent 任务（空=不跑 agent）
AGENT_STEPS=50    # agent 步数上限
SKIP_KILL=false   # 跳过杀旧进程
KEEP_ALIVE=false  # agent 完成后不中止 ROS 栈
RECOMPUTE_IK=false  # 重新生成 IK 表（需 MoveIt 运行）
CMD=""            # status | stop | debug | recompute（调试命令，不启动）

# ── Parse CLI args ──
while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim)          MODE="sim";          shift ;;
    --hw)           MODE="hw";           shift ;;
    --port)         HW_PORT="$2";        shift 2 ;;
    --cube)
      if [[ "$2" == "random" ]] || [[ "$2" == "r" ]]; then
        CUBE_X="random"; CUBE_Y="random"; CUBE_Z="random"; shift
      else
        CUBE_X="$2"; CUBE_Y="$3"; CUBE_Z="$4"; shift 3
      fi
      shift ;;
	    --place)
	      # --place alone = auto, --place X Y Z = explicit
	      if [[ $# -ge 4 ]] && [[ "$2" =~ ^-?[0-9] ]]; then
	        PLACE_X="$2"; PLACE_Y="$3"; PLACE_Z="$4"; shift 4
	      else
	        PLACE_X="auto"; PLACE_Y=""; PLACE_Z=""; shift
	      fi ;;  # auto: read from spawn output
    --no-place)     PLACE_X=""; PLACE_Y=""; PLACE_Z=""; shift ;;  # 显式跳过放置
    --agent)        AGENT_TASK="$2";     shift 2 ;;
    --steps)        AGENT_STEPS="$2";    shift 2 ;;
    --no-kill)      SKIP_KILL=true;      shift ;;
    --keep-alive)   KEEP_ALIVE=true;     shift ;;
    --recompute-ik) RECOMPUTE_IK=true;    shift ;;
    --status)       CMD="status";        shift ;;
    --stop)         CMD="stop";          shift ;;
    --debug)        CMD="debug";         shift ;;
    -h|--help)
      echo "Usage: $0 [OPTIONS]"
      echo ""
      echo "Options:"
      echo "  --sim             Simulation mode (mock_components)"
      echo "  --hw              Hardware mode (real SO100 arm)"
      echo "  --port PORT       Serial port for hardware (default: auto-detect)"
      echo "  --cube X Y Z      Cube spawn (default: 0.15 -0.12 0.06, r=random)"
      echo "  --place [X Y Z]  Place target (enter=auto from cube, skip=no place, or X Y Z)"
      echo "  --no-place        Disable place target"
      echo "  --agent TASK      Run agent with task after launch"
      echo "  --steps N         Agent steps limit (default: 50)"
      echo "  --no-kill         Don't kill existing processes first"
      echo "  --keep-alive      Keep ROS stack alive after agent finishes"
      echo "  --recompute-ik    Recompute IK table after launch (needs MoveIt)"
      echo ""
      echo "Debug commands (no launch, just inspect/control):"
      echo "  --status          Show node health, joints, cube state"
      echo "  --stop            Kill all ROS processes"
      echo "  --debug           Full diagnostic dump (AI-friendly)"
      echo ""
      echo "Examples:"
      echo "  $0 --sim --cube 0.15 -0.12 0.06"
      echo "  $0 --hw --port /dev/ttyACM1 --agent 'pick red_cube'"
      echo "  $0 --hw --cube 0.15 -0.12 0.06 --place            # auto place target"
      echo "  $0 --hw --cube 0.15 -0.12 0.06 --place 0.20 -0.10 0.06"
      echo "  $0 --hw --cube 0.15 -0.12 0.06 --no-place          # pick only"
      echo "  $0 --status"
      echo "  $0 --debug"
      exit 0 ;;
    *) err "Unknown option: $1"; exit 1 ;;
  esac
done

# ═══════════════════════════════════════════════════════════════════════
# 调试命令：不启动任何东西，只检查/控制
# ═══════════════════════════════════════════════════════════════════════

# --status: 快速查看当前系统状态
#   检查项：ROS 节点是否在线、控制器是否 active、关节值、立方体状态
#   AI 用法：启动前确认环境、调试时定位问题
_do_status() {
  source "$ROS_SETUP" || return 0
  source "$INSTALL_SETUP" 2>/dev/null || true
  echo ""
  echo -e "${BOLD}── ROS Nodes ──${NC}"
  ros2 node list 2>/dev/null | head -20 || echo "(none)"
  echo ""
  echo -e "${BOLD}── Controllers ──${NC}"
  # 预期输出：so100_controller active, joint_state_broadcaster active
  ros2 control list_controllers 2>/dev/null || echo "(none)"
  echo ""
  echo -e "${BOLD}── Joint States (/joint_states) ──${NC}"
  # 6个关节值（rad）：shoulder_pan, shoulder_lift, elbow_flex,
  #                   wrist_flex, wrist_roll, gripper
  # hw 模式反映实机位置，sim 模式反映 mock 状态
  # 如果全零 → bridge 没连上（hw）或刚启动（sim）
  timeout 2 ros2 topic echo /joint_states --once 2>/dev/null || echo "(no data)"
  echo ""
  echo -e "${BOLD}── Cube State (/cube/red_cube/state) ──${NC}"
  # resting = 未抓住 | grasped = 已抓住 | no_position = 未生成
  timeout 2 ros2 topic echo /cube/red_cube/state --once 2>/dev/null || echo "(no data)"
  echo ""
  echo -e "${BOLD}── Cube Pose (/cube/red_cube/pose) ──${NC}"
  # 立方体世界坐标 — RViz 显示依赖此 topic
  timeout 2 ros2 topic echo /cube/red_cube/pose --once 2>/dev/null | grep "position:" -A3 || echo "(no data)"
  echo ""
  echo -e "${BOLD}── Cube Grasp (/cube/red_cube/grasp) ──${NC}"
  # [grasp_state, ee_x, ee_y, ee_z] — EE 指尖位置 + 抓取状态
  timeout 2 ros2 topic echo /cube/red_cube/grasp --once 2>/dev/null || echo "(no data)"
}

# --stop: 杀全部 ROS 相关进程
#   包括：ros2_control_node, move_group, rviz2, bridge, cube_state_publisher 等
_do_stop() {
  msg "Stopping all ROS processes..."
  pkill -9 -f "ros2_control_node" 2>/dev/null || true
  pkill -9 -f "move_group" 2>/dev/null || true
  pkill -9 -f "rviz2" 2>/dev/null || true
  pkill -9 -f "robot_state_publisher" 2>/dev/null || true
  pkill -9 -f "cube_state_publisher" 2>/dev/null || true
  pkill -9 -f "spawn_random_cube" 2>/dev/null || true
  pkill -9 -f "so100_hardware_bridge" 2>/dev/null || true
  pkill -9 -f "static_transform_publisher" 2>/dev/null || true
  pkill -9 -f "spawner" 2>/dev/null || true
  msg "All stopped."
}

# --debug: 完整诊断 dump
#   输出所有子系统状态，格式化为机器可读的段落
#   AI 用法：直接运行，从输出定位问题所在
_do_debug() {
  source "$ROS_SETUP" 2>/dev/null || true
  source "$INSTALL_SETUP" 2>/dev/null || true
  echo "=== DEBUG DUMP ==="

  echo "--- Nodes ---"
  # 关键节点：controller_manager, move_group, robot_state_publisher,
  #           cube_state_publisher, so100_controller
  # 缺少任何一个都说明启动不完整
  ros2 node list 2>/dev/null || echo "ERROR: no nodes"

  echo "--- Controllers ---"
  # 必须看到 so100_controller = active，否则 execute 会失败
  ros2 control list_controllers 2>/dev/null || echo "ERROR: no controllers"

  echo "--- Joint States ---"
  # 全零 = bridge 问题（hw）或未初始化（sim）
  timeout 2 ros2 topic echo /joint_states --once 2>/dev/null || echo "ERROR: no joint_states"

  echo "--- Cube State ---"
  # resting/grasped/no_position
  timeout 2 ros2 topic echo /cube/red_cube/state --once 2>/dev/null || echo "ERROR: no cube state"

  echo "--- Cube Grasp ---"
  # [state_val, ee_x, ee_y, ee_z] — EE 指尖位置 + 抓取状态
  timeout 2 ros2 topic echo /cube/red_cube/grasp --once 2>/dev/null || echo "ERROR: no cube grasp"

  echo "--- Cube Pose ---"
  # 立方体世界坐标 [x, y, z]
  timeout 2 ros2 topic echo /cube/red_cube/pose --once 2>/dev/null || echo "ERROR: no cube pose"

  echo "--- Bridge Process ---"
  # hw 模式必须有 bridge 进程，否则 C++ plugin 无法通信
  ps aux | grep -i "so100_hardware_bridge" | grep -v grep || echo "(not running)"

  echo "--- Socket ---"
  # /tmp/so100_hardware.sock 必须存在（hw 模式）
  ls -la /tmp/so100_hardware.sock 2>/dev/null || echo "(no socket)"

  echo "--- Serial Ports ---"
  # 列出可用串口，hw 模式需要 /dev/ttyACM* 或 /dev/ttyUSB*
  ls -la /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "(none)"

  echo "--- Python so100_tools ---"
  # 直接调用 so100_control 获取内部状态
  # hw_mode: True/False — 是否连接实机
  # joints: 当前关节位置
  # cube: 立方体抓取状态和位置
  cd "$SCRIPT_DIR"
  timeout 5 python3 -c "
from so100_tools import so100_control, _get_sim, _hardware_mode
sim, err = _get_sim()
print(f'sim: {\"OK\" if sim else err}')
print(f'hw_mode: {_hardware_mode}')
if sim:
    cur = sim.get_current()
    print(f'joints: {cur}')
r = so100_control({'action': 'get_cube_state', 'cube_name': 'red_cube'})
print(f'cube: success={r.get(\"success\")} state={r.get(\"grasp_state\",\"?\")} pos={r.get(\"cube_position\",\"?\")}')
" 2>&1 || echo "ERROR: so100_tools import/run failed"
  echo "=== END DEBUG ==="
}

case "$CMD" in
  status) _do_status; exit 0 ;;
  stop)   _do_stop;   exit 0 ;;
  debug)  _do_debug;  exit 0 ;;
esac

# ═══════════════════════════════════════════════════════════════════════
# 交互菜单（未指定 --sim 或 --hw 时进入）
# ═══════════════════════════════════════════════════════════════════════

if [[ -z "$MODE" ]]; then
  echo ""
  echo -e "${BOLD}═══════════════════════════════════════"
  echo -e "  SO100 Robot Launcher"
  echo -e "═══════════════════════════════════════${NC}"
  echo ""
  echo -e "  ${CYAN}1)${NC} Sim mode  (mock_components, no real arm)"
  echo -e "  ${CYAN}2)${NC} HW mode   (real SO100 arm)"
  echo -e "  ${CYAN}i)${NC} Sim + Recompute IK table (first-time setup)"
  echo -e "  ${CYAN}s)${NC} Status    (check running system)"
  echo -e "  ${CYAN}d)${NC} Debug     (full diagnostic dump)"
  echo -e "  ${CYAN}k)${NC} Stop      (kill all ROS processes)"
  echo ""
  read -rp "  Select [1/2/i/s/d/k]: " mode_choice
  case "$mode_choice" in
    1) MODE="sim" ;;
    2) MODE="hw" ;;
    i) MODE="sim"; RECOMPUTE_IK=true ;;
    s) _do_status; exit 0 ;;
    d) _do_debug;  exit 0 ;;
    k) _do_stop;   exit 0 ;;
    *) err "Invalid choice"; exit 1 ;;
  esac
  echo ""

  # Cube 位置
  # 推荐安全位置: (0.15, -0.12, 0.06) — 已验证 sim+hw 可达
  # 避免太近底座 X<0.03，太远 距底座>0.30m
  read -rp "  Cube spawn (enter=0.15 -0.12 0.06, r=random, or X Y Z): " cube_input
  if [[ "$cube_input" == "random" ]] || [[ "$cube_input" == "r" ]]; then
    CUBE_X="random"; CUBE_Y="random"; CUBE_Z="random"
  elif [[ -n "$cube_input" ]]; then
    read -r CUBE_X CUBE_Y CUBE_Z <<< "$cube_input"
  fi

  # Place 目标
  read -rp "  Place target (enter=auto from cube, skip=no place, or X Y Z): " place_input
  if [[ "$place_input" == "skip" ]]; then
    PLACE_X=""; PLACE_Y=""; PLACE_Z=""   # disable place
  elif [[ -n "$place_input" ]]; then
    read -r PLACE_X PLACE_Y PLACE_Z <<< "$place_input"  # custom coords
  else
    PLACE_X="auto"   # auto-generate from spawn
  fi

  # Agent 任务（留空跳过，手动启动）
  # 常用: "抓起 red_cube" / "抓起 red_cube 并放到 (0.20, -0.10, 0.06)"
  read -rp "  Agent task (enter to skip): " agent_input
  if [[ -n "$agent_input" ]]; then
    AGENT_TASK="$agent_input"
    read -rp "  Steps limit (enter for 50): " steps_input
    AGENT_STEPS="${steps_input:-50}"
  fi
  echo ""
fi

# --recompute-ik: 重新生成 IK 查表
#   MoveIt 必须在运行中（/compute_ik 服务可用）。耗时 2-5 分钟。
#   AI 用法：首次启动或 URDF/代码变更后需要重新计算。
_do_recompute_ik() {
  msg "Recomputing IK table (this takes 2-5 minutes)..."
  IK_TABLE_DIR="$LEROBOT_DIR/src/lerobot/skill/ros/so100_hardware/src"
  IK_TABLE_SCRIPT="$IK_TABLE_DIR/precompute_ik_table.py"

  if [[ ! -f "$IK_TABLE_SCRIPT" ]]; then
    err "precompute_ik_table.py not found at $IK_TABLE_SCRIPT"
    return 1
  fi

  # 检查 /compute_ik 服务是否可用（MoveIt 刚启动可能需要几秒注册）
  # 注意：MoveIt "You can start planning now!" 之后服务才完全注册
  msg "Waiting for /compute_ik service..."
  for i in $(seq 1 30); do
    if timeout 3 ros2 service list 2>/dev/null | grep -q "/compute_ik"; then
      msg "/compute_ik ready."
      break
    fi
    if [[ $i -eq 30 ]]; then
      err "MoveIt /compute_ik service not available after 90s"
      return 1
    fi
    sleep 3
  done

  # 清理旧表
  rm -f "$IK_TABLE_DIR"/ik_table.json "$IK_TABLE_DIR"/ik_table_*.json 2>/dev/null || true

  # 运行预计算（使用 source 目录的 Python 环境）
  cd "$IK_TABLE_DIR"
  python3 -u "$IK_TABLE_SCRIPT" --resolution 0.03 --force --no-plan-check 2>&1 || true
  cd - > /dev/null
  # Check if ik_table symlink was created (SIGABRT on rclpy shutdown is non-fatal)
  if [[ -L "$IK_TABLE_DIR/ik_table.json" ]]; then
    msg "IK table recomputed successfully."
    return 0
  else
    err "IK table recompute FAILED."
    return 1
  fi
}

# ── /joint_states 话题校验 ─────────────────────────────────────────────
# 多个发布者会导致 RViz 模型闪烁（两个状态源交替渲染）。
# 常见多余发布者：joint_state_publisher（GUI工具，发默认全0）、旧 launch 残留。
# 不自动清理（可能误杀合法节点），只列出供用户手动处理。
_check_joint_states_topic() {
  local topic="/joint_states"
  local count
  count=$(ros2 topic info "$topic" 2>/dev/null | grep "Publisher count" | grep -oP '\d+')
  if [[ -z "$count" ]]; then
    warn "$topic: 话题不存在"
    return 1
  fi

  if [[ "$count" -eq 0 ]]; then
    warn "$topic: 0 个发布者 — RViz 中看不到机械臂"
    return 1
  fi

  if [[ "$count" -eq 1 ]]; then
    local pub_name
    pub_name=$(ros2 topic info "$topic" -v 2>/dev/null | grep "Node name" | head -1 | awk '{print $NF}')
    msg "$topic: 1 个发布者 → $pub_name"
    return 0
  fi

  # 多个发布者 — 只列出，不自动清理
  warn "╔══════════════════════════════════════════════════════╗"
  warn "║  $topic: ${count} 个发布者（模型可能闪烁）"
  warn "╠══════════════════════════════════════════════════════╣"
  ros2 topic info "$topic" -v 2>/dev/null | grep "Node name" | while read -r _ _ node; do
    warn "║    $node"
  done
  warn "╠══════════════════════════════════════════════════════╣"
  warn "║  手动清理: pkill -f <冗余节点名>"
  warn "║  或在另一个终端: ros2 node kill <节点名>"
  warn "╚══════════════════════════════════════════════════════╝"
  return 1
}

# ═══════════════════════════════════════════════════════════════════════
# 启动流程
# ═══════════════════════════════════════════════════════════════════════

# ── Step 1: Kill old processes ──
# 清理残留进程。常见问题：上次 launch 未正确退出，节点端口仍占用。
if [[ "$SKIP_KILL" != true ]]; then
  msg "Killing old processes..."
  pkill -9 -f "ros2_control_node" 2>/dev/null || true
  pkill -9 -f "move_group" 2>/dev/null || true
  pkill -9 -f "rviz2" 2>/dev/null || true
  pkill -9 -f "robot_state_publisher" 2>/dev/null || true
  pkill -9 -f "cube_state_publisher" 2>/dev/null || true
  pkill -9 -f "spawn_random_cube" 2>/dev/null || true
  pkill -9 -f "so100_hardware_bridge" 2>/dev/null || true
  pkill -9 -f "static_transform_publisher" 2>/dev/null || true
  pkill -9 -f "spawner" 2>/dev/null || true
  pkill -9 -f "joint_state_publisher" 2>/dev/null || true
  sleep 2
  msg "Old processes cleaned."
fi

# ── Step 2: Source ROS ──
# 必须在 launch 前 source，否则 ros2 命令和 Python 导入都不可用
source "$ROS_SETUP"
source "$INSTALL_SETUP"

# ── Step 3: Launch ROS stack ──
# launch 文件会自动启动：ros2_control, move_group, rviz, controllers, bridge
# sim 模式：mock_components 模拟关节，不需要串口
# hw 模式：C++ plugin 通过 bridge 与实机通信，需要串口
if [[ "$MODE" == "sim" ]]; then
  msg "Launching ROS stack (sim mode)..."
  ros2 launch so100_hardware so100_hardware.launch.py use_hardware:=false &
else
  # 自动检测串口：遍历 ttyACM/ttyUSB，跳过摄像头设备
  if [[ -z "$HW_PORT" ]]; then
    for p in /dev/ttyACM0 /dev/ttyACM1 /dev/ttyUSB0 /dev/ttyUSB1; do
      if [[ -e "$p" ]]; then
        # 检查 by-id 跳过摄像头（Camera 设备也会注册为 ttyACM）
        if ls -la /dev/serial/by-id/ 2>/dev/null | grep -q "$(basename $p)"; then
          by_id=$(ls -la /dev/serial/by-id/ 2>/dev/null | grep "$(basename $p)" | head -1)
          if echo "$by_id" | grep -qi "camera"; then
            continue
          fi
        fi
        HW_PORT="$p"
        msg "Auto-detected serial port: $HW_PORT"
        break
      fi
    done
    if [[ -z "$HW_PORT" ]]; then
      err "No serial port found. Use --port to specify."
      exit 1
    fi
  fi
  # ── 校准检测（hw 模式必须）──
  CALIB_FILE="$HOME/.cache/huggingface/lerobot/calibration/robots/so_follower/SO100.json"
  if [[ -f "$CALIB_FILE" ]]; then
    msg "Calibration file found: $CALIB_FILE"
  else
    warn "No calibration file found. Running interactive calibration..."
    echo ""
    echo -e "${BOLD}SO100 电机校准${NC}"
    echo "  需要手动移动机械臂完成以下步骤："
    echo "  1. 移到中间位置 → ENTER"
    echo "  2. 依次转动各关节到极限 → ENTER"
    echo "  3. 移到 URDF 零位 → ENTER"
    echo ""
    conda run -n lerobot python3 "$SCRIPT_DIR/calibrate_so100.py" "$HW_PORT"
    if [[ $? -ne 0 ]]; then
      err "Calibration failed. Cannot start hardware mode."
      exit 1
    fi
    msg "Calibration complete."
  fi

  # launch 默认端口是 /dev/ttyACM2（错的），必须显式传 port
  msg "Launching ROS stack (hw mode, port=$HW_PORT)..."
  ros2 launch so100_hardware so100_hardware.launch.py \
    use_hardware:=true port:="$HW_PORT" &
fi
LAUNCH_PID=$!

# ── Step 4: Wait for MoveIt ──
# MoveIt 初始化需要 ~10s。超时 30s 仍未就绪说明 launch 有问题。
msg "Waiting for MoveIt..."
for i in $(seq 1 30); do
  if ros2 node list 2>/dev/null | grep -q "move_group"; then
    msg "MoveIt ready."
    break
  fi
  if [[ $i -eq 30 ]]; then
    err "MoveIt not ready after 30s. Check launch output."
    exit 1
  fi
  sleep 1
done

# ── Step 5: Verify nodes ──
# 三个关键节点：controller_manager（关节控制）、move_group（规划）、
#               robot_state_publisher（TF）
msg "Checking nodes..."
FOUND=true
for node in controller_manager move_group robot_state_publisher; do
  if ! ros2 node list 2>/dev/null | grep -q "$node"; then
    warn "Missing node: $node"
    FOUND=false
  fi
done
if [[ "$FOUND" != true ]]; then
  err "Some nodes missing. Check launch output."
  exit 1
fi

# Controller 必须是 active 状态，否则 plan/execute 会失败
if ros2 control list_controllers 2>/dev/null | grep -q "active"; then
  msg "Controller active."
else
  warn "Controller not active."
fi

# ── Step 5.1: Verify /joint_states topic ──
# 多个发布者会导致 RViz 模型闪烁（两个状态源交替渲染）
_check_joint_states_topic

# ── Step 5.5: Recompute IK table (optional) ──
# 首次启动或代码变更后需要重新生成。耗时 2-5 分钟。
if [[ "$RECOMPUTE_IK" == true ]]; then
  msg "IK recompute enabled."
  if ! _do_recompute_ik; then
    err "IK table recompute failed. Aborting launch."
    kill $LAUNCH_PID 2>/dev/null || true
    exit 1
  fi
fi

# ── Step 6: Spawn cube ──
# 在 ROS 系统中注册虚拟立方体坐标。
# 这不是物理立方体——只是在 cube_state_publisher 和 MoveIt 中注册一个位置。
# cube_state_publisher 会持续发布 /cube/{name}/pose, /cube/{name}/grasp, /cube/{name}/state
# spawn_random_cube.py 同时会自动生成 place target 并写入 /tmp/cube_{name}_place.txt
if [[ "$CUBE_X" == "random" ]]; then
  msg "Spawning cube at RANDOM position..."
  SPAWN_ARGS=(--name red_cube --validate-ik --z-min 0.03 --z-max 0.20)
else
  msg "Spawning cube at ($CUBE_X, $CUBE_Y, $CUBE_Z)..."
  SPAWN_ARGS=(--name red_cube --x "$CUBE_X" --y "$CUBE_Y" --z "$CUBE_Z")
fi

# Handle place target args for spawn
if [[ "$PLACE_X" == "auto" ]]; then
  :  # no extra args — let spawn auto-generate
elif [[ -n "$PLACE_X" ]]; then
  SPAWN_ARGS+=(--place-x "$PLACE_X" --place-y "$PLACE_Y" --place-z "$PLACE_Z")
elif [[ "$PLACE_X" == "" ]]; then
  SPAWN_ARGS+=(--no-place)
fi

# Spawn with retry (random positions may fail IK validation)
SPAWN_OK=false
MAX_SPAWN_RETRIES=5
for spawn_attempt in $(seq 1 $MAX_SPAWN_RETRIES); do
  SPAWN_OUTPUT=$(python3 "$LEROBOT_DIR/src/lerobot/skill/ros/so100_hardware/src/spawn_random_cube.py" "${SPAWN_ARGS[@]}" 2>&1)
  SPAWN_EXIT=$?
  echo "$SPAWN_OUTPUT"

  if [[ $SPAWN_EXIT -eq 0 ]]; then
    SPAWN_OK=true
    break
  fi

  if [[ "$CUBE_X" == "random" ]]; then
    warn "Spawn attempt $spawn_attempt/$MAX_SPAWN_RETRIES failed (exit=$SPAWN_EXIT), retrying..."
    sleep 1
  else
    err "Spawn failed for explicit position ($CUBE_X, $CUBE_Y, $CUBE_Z)"
    break
  fi
done

if [[ "$SPAWN_OK" != true ]]; then
  err "Cube spawn FAILED after $spawn_attempt attempts. Aborting launch."
  kill $LAUNCH_PID 2>/dev/null || true
  exit 1
fi

# Read auto-generated place target from spawn output
if [[ "$PLACE_X" == "auto" ]] || [[ -z "$PLACE_X" && "$PLACE_X" != "" ]]; then
  PLACE_LINE=$(echo "$SPAWN_OUTPUT" | grep "^PLACE_TARGET=")
  if [[ -n "$PLACE_LINE" ]]; then
    IFS="," read -r PLACE_X PLACE_Y PLACE_Z <<< "${PLACE_LINE#PLACE_TARGET=}"
    msg "Auto place target: ($PLACE_X, $PLACE_Y, $PLACE_Z)"
  fi
fi

# Read actual cube position after spawn (random mode overrides the "random" placeholder)
if [[ "$CUBE_X" == "random" ]]; then
  POS_FILE="/tmp/cube_red_cube_pos.txt"
  if [[ -f "$POS_FILE" ]]; then
    IFS="," read -r CUBE_X CUBE_Y CUBE_Z < "$POS_FILE"
    msg "Cube spawned at: ($CUBE_X, $CUBE_Y, $CUBE_Z)"
  else
    warn "Position file not found: $POS_FILE"
  fi
fi

# ── Step 6b: Add cube to MoveIt scene (so it appears in RViz) ──
# spawn_random_cube 只注册坐标到 cube_state_publisher，不会在 RViz 显示。
# 需要额外调用 add_obstacle 在 MoveIt planning scene 中添加碰撞体，RViz 才能看到立方体。
msg "Adding cube to MoveIt scene (visible in RViz)..."
cd "$SCRIPT_DIR"
python3 -c "
from so100_tools import so100_control
r = so100_control({
    'action': 'add_obstacle',
    'obstacle_name': 'red_cube',
    'obstacle_size': [0.04, 0.04, 0.04],
    'obstacle_position': [$CUBE_X, $CUBE_Y, $CUBE_Z],
})
print('OK' if r.get('success') else 'SKIP: ' + r.get('output', '')[:80])
" || warn "MoveIt obstacle add skipped."
cd - > /dev/null

# ── Step 7: Verify cube (pose + grasp + state → confirms RViz visibility) ──
# 预期状态：resting（未抓住），pose 有坐标，grasp state_val=0
# no_position → spawn_random_cube 写的文件没被 cube_state_publisher 读到
# grasped → arm 可能离 cube 太近，几何检测误判
# 重试机制：cube_state_publisher 需要等 /joint_states 到达才能发布完整数据
echo ""
echo -e "${BOLD}── Cube Verification (/cube/red_cube/*) ──${NC}"
VERIFY_OK=false
for retry in 1 2 3; do
  sleep 1
  # Check state
  CUBE_STATE=$(timeout 3 ros2 topic echo /cube/red_cube/state --once 2>/dev/null | grep "data:" | head -1 | awk '{print $2}' | tr -d "'")
  # Check pose → confirms cube appears in RViz at the right position
  CUBE_POSE=$(timeout 3 ros2 topic echo /cube/red_cube/pose --once 2>/dev/null | grep -A1 "position:" | grep "x:" | head -1)
  # Check grasp → confirms EE-cube tracking is live
  CUBE_GRASP=$(timeout 3 ros2 topic echo /cube/red_cube/grasp --once 2>/dev/null | head -1)

  if [[ -n "$CUBE_STATE" ]] && [[ -n "$CUBE_POSE" ]] && [[ -n "$CUBE_GRASP" ]]; then
    VERIFY_OK=true
    break
  fi
  [[ $retry -lt 3 ]] && msg "Cube topics not ready, retrying ($retry/3)..."
done

if [[ "$CUBE_STATE" == "resting" ]]; then
  echo -e "  state:  ${GREEN}resting ✓${NC}"
elif [[ "$CUBE_STATE" == "no_position" ]]; then
  echo -e "  state:  ${RED}no_position ✗${NC} — cube_state_publisher may not have received spawn"
else
  echo -e "  state:  ${YELLOW}${CUBE_STATE:-unknown}${NC}"
fi

if [[ -n "$CUBE_POSE" ]]; then
  echo -e "  pose:   ${GREEN}published ✓${NC} — cube visible in RViz"
else
  echo -e "  pose:   ${RED}not publishing ✗${NC} — cube NOT visible in RViz"
fi

if [[ -n "$CUBE_GRASP" ]]; then
  echo -e "  grasp:  ${GREEN}published ✓${NC}"
else
  echo -e "  grasp:  ${RED}not publishing ✗${NC}"
fi

if [[ "$VERIFY_OK" != true ]]; then
  warn "Some cube topics not publishing after 3 retries. Check cube_state_publisher."
fi
echo ""

# ── Step 8: Move arm to safe home ──
# 全零 home 中 shoulder_lift=0 在关节限位上，OMPL 难以从此处规划。
# 移动到 shoulder_lift=0.3 的安全位置，给 OMPL 一个合理的起点。
if [[ "$MODE" == "sim" ]] || [[ "$MODE" == "hw" ]]; then
  msg "Moving arm to safe home position..."
  cd "$SCRIPT_DIR"
  python3 -c "
from so100_tools import so100_control
target = {'shoulder_pan': 0.0, 'shoulder_lift': 0.3, 'elbow_flex': 0.0,
          'wrist_flex': 0.0, 'wrist_roll': 0.0, 'gripper': 0.0}
r = so100_control({'action': 'plan', 'joints': target})
if r.get('success'):
    so100_control({'action': 'execute', 'joints': target})
    print('OK')
else:
    print('SKIP:', r.get('output','')[:100])
" 2>/dev/null || warn "Home move skipped."
  cd - > /dev/null
fi

# ── Step 9: Run agent (optional) ──
# agent.py 是分层 agent（规划→子任务→工具调用）
# 如果指定了 --place，会自动拼接到任务描述中
if [[ -n "$AGENT_TASK" ]]; then
  msg "Running agent: $AGENT_TASK (steps=$AGENT_STEPS)"

  FULL_TASK="$AGENT_TASK"
  if [[ -n "$PLACE_X" ]]; then
    FULL_TASK="$AGENT_TASK 并放到 ($PLACE_X, $PLACE_Y, $PLACE_Z)"
  fi

  cd "$SCRIPT_DIR"
  python3 agent.py --task "$FULL_TASK" --steps "$AGENT_STEPS" 2>&1 || true
  cd - > /dev/null
fi

# ── Summary ──
echo ""
echo -e "${BOLD}═══════════════════════════════════════${NC}"
msg "Launch complete."
echo -e "  Mode:       ${CYAN}$MODE${NC}"
echo -e "  Cube:       ${CYAN}($CUBE_X, $CUBE_Y, $CUBE_Z)${NC}"
if [[ -n "$PLACE_X" ]]; then
  echo -e "  Place:      ${CYAN}($PLACE_X, $PLACE_Y, $PLACE_Z)${NC}"
fi
if [[ -n "$AGENT_TASK" ]]; then
  echo -e "  Agent:      ${CYAN}$AGENT_TASK${NC}"
else
  echo -e "  Agent:      ${YELLOW}not started (run manually)${NC}"
  echo ""
  echo -e "  ${YELLOW}To run agent:${NC}"
  echo -e "    cd $SCRIPT_DIR"
  echo -e "    python3 agent.py --task \"抓起 red_cube\" --steps 50"
fi
echo -e "  Launch PID: ${CYAN}$LAUNCH_PID${NC}"
echo ""

if [[ -n "$AGENT_TASK" ]]; then
  if [[ "$KEEP_ALIVE" == true ]]; then
    msg "Agent completed. ROS stack kept alive (--keep-alive). Press Ctrl+C to stop."
    wait $LAUNCH_PID 2>/dev/null || true
  else
    msg "Agent completed. Stopping ROS stack..."
    kill $LAUNCH_PID 2>/dev/null || true
    sleep 1
    pkill -9 -f "ros2_control_node" 2>/dev/null || true
    pkill -9 -f "move_group" 2>/dev/null || true
    pkill -9 -f "rviz2" 2>/dev/null || true
    pkill -9 -f "robot_state_publisher" 2>/dev/null || true
    pkill -9 -f "cube_state_publisher" 2>/dev/null || true
    pkill -9 -f "static_transform_publisher" 2>/dev/null || true
    msg "ROS stack stopped."
  fi
else
  msg "Press Ctrl+C to stop everything."
  wait $LAUNCH_PID 2>/dev/null || true
fi
