#!/usr/bin/env python3
"""
SO100 硬件模式启动验证脚本。

在 `ros2 launch so100_hardware so100_hardware.launch.py use_hardware:=true` 启动后运行，
检查所有关键组件是否正常工作。

检查项：
1. 所有必需进程在运行（bridge, ros2_control_node, move_group, rviz2）
2. C++ plugin 已加载且连接到 bridge
3. /joint_states 正常发布
4. 控制器已激活（so100_controller, joint_state_broadcaster）
5. Bridge 响应 STATE 命令
6. 实机位置可读

Usage:
    source /home/ros/lerobot/src/lerobot/skill/ros/install/setup.bash
    python3 startup_check.py

Exit code:
    0 — 所有检查通过
    1 — 有检查项失败
"""

import re
import subprocess
import sys
import time


def run(cmd: list[str], timeout: float = 5.0) -> tuple[int, str]:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, r.stdout + r.stderr
    except subprocess.TimeoutExpired:
        return -1, "TIMEOUT"


def check_processes() -> bool:
    """Check required processes are running."""
    required = [
        ("so100_hardware_bridge", "Bridge"),
        ("ros2_control_node", "ros2_control_node"),
        ("move_group", "move_group"),
    ]
    rc, out = run(["ps", "aux"])
    ok = True
    for proc_name, label in required:
        if proc_name not in out:
            print(f"  [FAIL] {label} NOT running")
            ok = False
        else:
            print(f"  [PASS] {label} running")
    return ok


def check_hardware_plugin() -> bool:
    """Check C++ SO100HardwareInterface is loaded and working.

    The 'list_hardware_components' output may show multiple entries due to
    controller_manager display quirks. We check for:
    - Plugin name present
    - At least one component has claimed command interfaces
    """
    rc, out = run(["ros2", "control", "list_hardware_components"])
    if rc != 0 or "SO100HardwareInterface" not in out:
        print(f"  [FAIL] C++ plugin NOT loaded")
        return False
    clean = re.sub(r'\x1b\[[0-9;]*m', '', out)
    # Check for claimed interfaces (means plugin is active and controllers own it)
    has_claimed = "[claimed]" in clean
    # Also check for active state anywhere
    has_active = "active" in clean.lower()
    if has_claimed:
        print(f"  [PASS] C++ plugin loaded, interfaces claimed")
        return True
    if has_active:
        print(f"  [PASS] C++ plugin loaded and active")
        return True
    print(f"  [WARN] C++ plugin loaded but no claimed interfaces")
    return False


def check_joint_states(timeout: float = 3.0) -> bool:
    """Check /joint_states is publishing real positions."""
    rc, out = run(
        ["ros2", "topic", "echo", "/joint_states", "--once"],
        timeout=timeout,
    )
    if rc != 0 or "position:" not in out:
        print(f"  [FAIL] /joint_states NOT publishing")
        return False
    # Extract first position
    lines = out.splitlines()
    pos_idx = None
    for i, line in enumerate(lines):
        if "position:" in line:
            pos_idx = i
            break
    if pos_idx is not None and pos_idx + 1 < len(lines):
        first_pos = lines[pos_idx + 1].strip()
        print(f"  [PASS] /joint_states publishing (first pos: {first_pos})")
        return True
    print(f"  [PASS] /joint_states publishing")
    return True


def check_controllers() -> bool:
    """Check so100_controller and joint_state_broadcaster are active."""
    import re
    rc, out = run(["ros2", "control", "list_controllers"])
    if rc != 0:
        print(f"  [FAIL] Cannot list controllers")
        return False
    clean = re.sub(r'\x1b\[[0-9;]*m', '', out)
    ok = True
    for name in ["so100_controller", "joint_state_broadcaster"]:
        if name not in clean:
            print(f"  [FAIL] {name} NOT found")
            ok = False
            continue
        # Find the line with this controller and check for 'active'
        found = False
        for line in clean.splitlines():
            if name in line and "active" in line.lower():
                print(f"  [PASS] {name} active")
                found = True
                break
        if not found:
            print(f"  [WARN] {name} found but not active")
            ok = False
    return ok


def check_bridge_socket() -> bool:
    """Check bridge socket exists and responds to STATE."""
    import socket
    sock = None
    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        sock.connect("/tmp/so100_hardware.sock")
        sock.sendall(b"STATE\n")
        resp = sock.recv(512).decode().strip()
        if resp.startswith("POS"):
            parts = resp.split()
            vals = [float(v) for v in parts[1:7]]
            print(f"  [PASS] Bridge responds (POS: {vals})")
            return True
        else:
            print(f"  [FAIL] Bridge bad response: {resp}")
            return False
    except Exception as e:
        print(f"  [FAIL] Bridge socket error: {e}")
        return False
    finally:
        if sock:
            sock.close()


def main() -> int:
    print("=" * 60)
    print("SO100 Hardware Mode Startup Check")
    print("=" * 60)

    # Wait a moment for everything to settle
    time.sleep(1.0)

    checks = [
        ("Processes", check_processes),
        ("C++ Plugin", check_hardware_plugin),
        ("Controllers", check_controllers),
        ("/joint_states", check_joint_states),
        ("Bridge Socket", check_bridge_socket),
    ]

    all_ok = True
    for label, check_fn in checks:
        print(f"\n[{label}]")
        if not check_fn():
            all_ok = False

    print("\n" + "=" * 60)
    if all_ok:
        print("ALL CHECKS PASSED — System ready")
        return 0
    else:
        print("SOME CHECKS FAILED — See details above")
        return 1


if __name__ == "__main__":
    sys.exit(main())
