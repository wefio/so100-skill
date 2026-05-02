# so100-skill

SO100 机械臂自主抓取技能，基于 [HHSDD](https://github.com/wefio/Hyper-Hierarchical-Spawn-Driven-Decision) Agent 框架。

Agent 自主完成 IK 计算、轨迹规划、夹爪控制和抓取验证，无需人工编程抓取流程。

## 系统架构

```
┌─────────────────────────────────────────────┐
│  HHSDD Agent (agent.py)                     │
│  通用框架：能量管理、子 Agent、经验、压缩    │
│  [git submodule]                            │
└───────────────┬─────────────────────────────┘
                │ Plugin API
┌───────────────▼─────────────────────────────┐
│  so100_plugin.py                            │
│  注册工具 + 验证 + 流程兜底 + 生命周期钩子  │
├─────────────────────────────────────────────┤
│  so100_tools.py     工具实现                │
│  task_verifier.py   通用任务验证框架         │
│  verify_tools.py    抓取验证                 │
│  pointer_store.py   Pointer 磁盘缓存        │
│  experience_store.py 经验库 (SQLite+FTS5)   │
└───────────────┬─────────────────────────────┘
                │ ROS2 / MoveIt2
┌───────────────▼─────────────────────────────┐
│  ROS Stack                                  │
│  so100_hardware     硬件接口 + bridge + FK   │
│  so100_moveit_config MoveIt2 运动规划配置    │
│  so100              URDF + 网格模型          │
└───────────────┬─────────────────────────────┘
                │
        ┌───────┴───────┐
        │  SO100 机械臂  │
        │  （实机/仿真） │
        └───────────────┘
```

## 依赖

| 组件 | 版本/说明 |
|------|-----------|
| [HHSDD](https://github.com/wefio/Hyper-Hierarchical-Spawn-Driven-Decision) | Agent 框架（git submodule） |
| ROS2 | Humble |
| MoveIt2 | 随 ROS2 Humble 安装 |
| [lerobot](https://github.com/huggingface/lerobot) | Motors 驱动（实机模式需要，已验证 commit `3b185f7f`） |
| Python | 3.10+ |
| anthropic | `pip install anthropic` |

## 快速开始

### 1. 克隆并初始化

```bash
git clone https://github.com/你的用户名/so100-skill.git
cd so100-skill
git submodule update --init --recursive
```

### 2. 编译 ROS 包

```bash
cd ros
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

### 3. 配置

```bash
cd agent/hhsdd
cp .env.example .env
# 编辑 .env 填入 ANTHROPIC_API_KEY
```

### 4. 运行

```bash
# 仿真模式（不需要实机）
./launch.sh --sim --cube random --agent "抓起 red_cube" --steps 30

# 硬件模式（需要 SO100 已连接）
./launch.sh --hw --cube 0.15 -0.12 0.06 --agent "抓起 red_cube" --steps 30
```

### 调试命令

```bash
./launch.sh --status   # 查看节点/joint/cube 状态
./launch.sh --debug    # 完整诊断
./launch.sh --stop     # 停止所有 ROS 进程
```

## 插件系统

SO100 通过 HHSDD 的插件 API 注册。`Config.PLUGINS` 控制加载：

```bash
PLUGINS=so100_plugin    # 加载 SO100 工具（默认）
PLUGINS=                # 禁用（纯通用模式，无机器人工具）
```

插件注册的工具：

| 工具 | 说明 |
|------|------|
| `so100_sense` | 感知：关节状态、cube 位置、场景信息 |
| `so100_move` | 运动：IK 计算、轨迹规划、执行 |
| `so100_grasp` | 抓取：cube 注册、附着、释放 |
| `so100_scene` | 场景：添加/移除障碍物 |
| `so100_skill` | 技能：搜索/保存学习到的技能 |
| `so100_distance` | 计算 EE→目标距离和方向 |
| `so100_screenshot` | RViz 截图 |
| `verify_grasp` | 抓取验证（EE 距离 + 附着检测） |

插件 API（`so100_plugin.py` 导出）：

| 方法 | 阶段 | 用途 |
|------|------|------|
| `get_tool_definitions()` | 启动 | 工具 schema |
| `get_tool_handlers()` | 启动 | handler 映射 |
| `get_cache_rules()` | 启动 | cache_control 前缀 |
| `get_platform_prompt_fragments()` | 启动 | 额外提示文本 |
| `on_agent_init()` | Agent 初始化 | 事件总线、验证器注册 |
| `on_run_start()` | 任务开始 | trace span |
| `on_tool_executed()` | 工具执行后 | IK 能量结算 |
| `on_subtask_loop()` | 子任务循环 | 验证反馈注入 |
| `inject_procedure_template()` | 任务分解 | 内置流程模板 |
| `check_procedure_fallback()` | 连续失败 | 流程兜底自动执行 |

## 项目结构

```
so100-skill/
├── agent/hhsdd/                  # HHSDD Agent + SO100 插件
│   ├── agent.py                  # HHSDD 通用 Agent 框架 [submodule]
│   ├── so100_plugin.py           # SO100 插件注册 + 生命周期钩子
│   ├── so100_tools.py            # SO100 工具实现
│   ├── task_verifier.py          # 通用验证框架（动态注册验证器）
│   ├── verify_tools.py           # 抓取验证
│   ├── pointer_store.py          # Pointer 缓存
│   ├── experience_store.py       # 经验库
│   ├── config.py                 # 配置
│   ├── launch.sh                 # 一键启动脚本
│   ├── .env.example              # 环境变量模板
│   ├── skills/so100/             # SO100 Skill 定义
│   └── scripts/                  # 辅助脚本
├── ros/
│   ├── so100_hardware/           # 硬件接口包
│   │   ├── src/
│   │   │   ├── so100_hardware_interface.cpp   # C++ 硬件接口
│   │   │   ├── so100_hardware_bridge.py       # Python bridge
│   │   │   ├── cube_state_publisher.py        # Cube 状态 + FK
│   │   │   └── spawn_random_cube.py           # 虚拟 cube 生成
│   │   ├── config/               # URDF / SRDF / 控制器配置
│   │   └── launch/               # launch 文件
│   ├── so100_moveit_config/      # MoveIt2 配置包
│   ├── so100/                    # URDF + 网格模型包
│   └── so101/                    # SO101 变体（未测试，需自行适配）
└── README.md
```

## 关于 SO101

`ros/so101/` 包含 SO101 机械臂的 URDF 和网格模型，但**未经过实际测试**，开发者手上只有 SO100。如需用于 SO101，需要自行适配硬件接口和 MoveIt 配置。

## 两种运行模式

### 仿真模式 (`--sim`)

- `mock_components` 模拟关节运动，不需要实机
- Cube 是虚拟的（通过 `spawn_random_cube.py` 注册坐标）
- 适合测试 IK/规划/抓取逻辑

### 硬件模式 (`--hw`)

- C++ 硬件接口通过 bridge 串口通信
- `/joint_states` 反映实机真实位置
- 需要串口设备（`/dev/ttyACM*`）
- 自动检测端口，默认 `/dev/ttyACM1`

## 配置参数

关键参数（在 `.env` 中设置）：

| 参数 | 默认 | 说明 |
|------|------|------|
| `PLUGINS` | `so100_plugin` | 插件模块列表 |
| `MAX_STEPS` | 60 | 最大步骤数 |
| `CONTEXT_BUDGET` | 204800 | 上下文窗口 |
| `TOOL_ENERGY_COST` | 200 | 单次工具调用预扣能量 |

## 已知问题

1. **Gripper 轨迹误差**：硬件模式下 gripper 闭合常有 2+ rad 误差（MoveIt 轨迹跟踪精度），但实际夹持有效，不影响抓取。
2. **IK 工作空间边界**：Cube z > 0.08m 时 top-down approach 的 IK 可能无解（wrist_flex 接近 URDF 限位）。降低 cube 高度或用侧面 approach。
3. **`robot_description` 警告**：`[WARN] robot_description parameter not found` — 无害。
4. **lerobot 兼容性**：lerobot 更新频繁，如遇兼容问题锁定到 `3b185f7f`。
