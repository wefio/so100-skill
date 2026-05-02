# SO100 + HHSDD 启动清单

## 1. MoveIt 仿真环境
```bash
cd /home/ros/lerobot/src/lerobot/skill/ros
source /opt/ros/humble/setup.bash && source install/setup.bash

# RViz + robot_state_publisher + joint_state_publisher
ros2 launch so100_moveit_config demo.launch.py &

# move_group (IK + 规划)
ros2 launch so100_moveit_config move_group.launch.py &
```

验证: `ros2 node list` 应包含 `/robot_state_publisher`, `/rviz2`, `/move_group`, `/joint_state_publisher`
验证: `ros2 service list | grep compute_ik` 应返回 `/compute_ik`

## 2. Spawn 立方体
```bash
python3 so100_hardware/src/spawn_random_cube.py --name red_cube
```

验证: `ros2 node list | grep cube` 应返回 `/cube_state_publisher_red_cube`

## 3. 运行 HHSDD Agent
```bash
cd /home/ros/lerobot/src/lerobot/skill/agent/hhsdd
unset ALL_PROXY all_proxy http_proxy https_proxy HTTP_PROXY HTTPS_PROXY ANTHROPIC_AUTH_TOKEN
python3 -u agent.py --task "抓取桌面上的红色立方体" --skill so100_arm --steps 60
```

注意: skill 名称是 `so100_arm`（不是 `so100`）

## 预计算 IK 表（首次运行，需 MoveIt）
```bash
python3 so100_hardware/src/precompute_ik_table.py --resolution 0.03
# 输出: so100_hardware/src/ik_table.json
```

## 清理
```bash
pkill -9 -f "ros2 launch|robot_state|move_group|rviz|cube_state|joint_state"
```
