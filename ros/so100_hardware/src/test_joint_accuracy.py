#!/usr/bin/env python3
"""Test joint execution accuracy via bridge socket.

Sends DIRECT_CMD to move each joint to specific positions,
then reads STATE to check actual position vs commanded.

Usage:
  # With bridge running (sim or hardware):
  python3 test_joint_accuracy.py
  python3 test_joint_accuracy.py --sock /tmp/so100_hardware.sock
  python3 test_joint_accuracy.py --axis shoulder_pan   # test single axis
"""
import argparse
import socket
import time
import sys

JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex",
               "wrist_flex", "wrist_roll", "gripper"]

# Safe test positions (rad) — well within URDF limits
# Each entry: (label, {joint_name: value})
TEST_POSITIONS = [
    ("home",     {"shoulder_pan": 0.0, "shoulder_lift": 0.3, "elbow_flex": -0.5,
                  "wrist_flex": 0.0, "wrist_roll": 0.0, "gripper": 0.3}),
    ("pan_left", {"shoulder_pan": -0.8, "shoulder_lift": 0.3, "elbow_flex": -0.5,
                  "wrist_flex": 0.0, "wrist_roll": 0.0, "gripper": 0.3}),
    ("pan_right",{"shoulder_pan": 0.8, "shoulder_lift": 0.3, "elbow_flex": -0.5,
                  "wrist_flex": 0.0, "wrist_roll": 0.0, "gripper": 0.3}),
    ("lift_up",  {"shoulder_pan": 0.0, "shoulder_lift": 1.2, "elbow_flex": -0.5,
                  "wrist_flex": 0.0, "wrist_roll": 0.0, "gripper": 0.3}),
    ("elbow_bend",{"shoulder_pan": 0.0, "shoulder_lift": 0.3, "elbow_flex": -1.5,
                   "wrist_flex": 0.5, "wrist_roll": 0.0, "gripper": 0.3}),
    ("wrist_mix",{"shoulder_pan": -0.4, "shoulder_lift": 0.6, "elbow_flex": -1.0,
                  "wrist_flex": -0.5, "wrist_roll": 0.8, "gripper": 0.3}),
    ("back_home",{"shoulder_pan": 0.0, "shoulder_lift": 0.3, "elbow_flex": -0.5,
                  "wrist_flex": 0.0, "wrist_roll": 0.0, "gripper": 0.3}),
]

SOCK_TIMEOUT = 5.0
SETTLE_TIME = 1.5  # wait after DIRECT_CMD before reading STATE


def send_cmd(sock, cmd_str):
    """Send command and receive response."""
    sock.sendall((cmd_str + "\n").encode())
    return sock.recv(256).decode().strip()


def read_state(sock):
    """Read current joint state via STATE command."""
    resp = send_cmd(sock, "STATE")
    if not resp.startswith("POS "):
        return None
    vals = resp[4:].split()
    return {name: float(v) for name, v in zip(JOINT_NAMES, vals)}


def main():
    parser = argparse.ArgumentParser(description="Test joint execution accuracy")
    parser.add_argument("--sock", default="/tmp/so100_hardware.sock",
                        help="Bridge socket path")
    parser.add_argument("--axis", default=None,
                        help="Only test specified axis (e.g. shoulder_pan)")
    parser.add_argument("--settle", type=float, default=SETTLE_TIME,
                        help="Wait time after command (seconds)")
    parser.add_argument("--positions", type=int, default=None,
                        help="Max positions to test (default: all)")
    args = parser.parse_args()

    # Connect
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(SOCK_TIMEOUT)
    try:
        sock.connect(args.sock)
    except (ConnectionRefusedError, FileNotFoundError) as e:
        print(f"ERROR: Cannot connect to {args.sock}: {e}")
        print("  Is the bridge running?")
        sys.exit(1)

    print(f"Connected to {args.sock}")

    # Read initial state
    initial = read_state(sock)
    if initial is None:
        print("ERROR: Failed to read STATE from bridge")
        sys.exit(1)

    print(f"Initial state: {initial}\n")

    # Filter positions if --axis
    positions = TEST_POSITIONS
    if args.positions:
        positions = positions[:args.positions]

    results = []
    axis_filter = args.axis

    for label, target in positions:
        print(f"--- {label} ---")
        print(f"  Target: {target}")

        # Build DIRECT_CMD
        vals = [f"{target.get(n, 0.0):.6f}" for n in JOINT_NAMES]
        cmd = "DIRECT_CMD " + " ".join(vals)

        resp = send_cmd(sock, cmd)
        if "ACK" not in resp:
            print(f"  ERROR: bridge returned: {resp}")
            continue

        # Wait for settle
        time.sleep(args.settle)

        # Read actual state
        actual = read_state(sock)
        if actual is None:
            print(f"  ERROR: failed to read state after command")
            continue

        # Compute errors
        errors = {}
        for name in JOINT_NAMES:
            t = target.get(name, 0.0)
            a = actual.get(name, 0.0)
            errors[name] = abs(t - a)

        # Print
        max_err = max(errors.values())
        max_axis = max(errors, key=errors.get)
        status = "OK" if max_err < 0.05 else ("WARN" if max_err < 0.15 else "FAIL")

        for name in JOINT_NAMES:
            if axis_filter and name != axis_filter:
                continue
            marker = " <<" if errors[name] == max_err else ""
            print(f"  {name:14s}: target={target.get(name,0):7.4f}  "
                  f"actual={actual[name]:7.4f}  err={errors[name]:.5f}{marker}")

        print(f"  => max error: {max_err:.5f} rad ({max_axis}) [{status}]")
        results.append((label, max_err, max_axis, status, errors))

    # Summary
    print("\n" + "=" * 60)
    print(f"{'Label':14s} {'MaxErr':>8s} {'Axis':14s} Status")
    print("-" * 60)
    total_max = 0.0
    fails = 0
    for label, max_err, max_axis, status, errors in results:
        print(f"{label:14s} {max_err:8.5f} {max_axis:14s} {status}")
        total_max = max(total_max, max_err)
        if status == "FAIL":
            fails += 1

    print("-" * 60)
    print(f"Overall max error: {total_max:.5f} rad")
    print(f"Pass: {len(results)-fails}/{len(results)} "
          f"(threshold: 0.05 rad OK, 0.15 rad WARN)")

    if axis_filter:
        # Per-axis summary
        print(f"\nPer-axis detail for '{axis_filter}':")
        for label, max_err, max_axis, status, errors in results:
            if axis_filter in errors:
                print(f"  {label:14s}: err={errors[axis_filter]:.5f}")

    sock.close()


if __name__ == "__main__":
    main()
