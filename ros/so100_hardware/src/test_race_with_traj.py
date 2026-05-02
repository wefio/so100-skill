#!/usr/bin/env python3
"""Test CMD/DIRECT_CMD race with active trajectory.

Simulates the real bug scenario:
1. Send a trajectory goal (shoulder_pan -> 1.0) via C++ ros2_control CMD path
2. While trajectory is executing, send DIRECT_CMD (shoulder_pan -> 0.3)
3. Monitor STATE to see if CMD overwrites the DIRECT_CMD target

This tests the race condition that caused "误差大 1.5~3.8".
"""
import socket
import time
import sys

JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex",
               "wrist_flex", "wrist_roll", "gripper"]
SOCK_PATH = "/tmp/so100_hardware.sock"

def send_cmd(sock, cmd):
    sock.sendall((cmd + "\n").encode())
    return sock.recv(256).decode().strip()

def read_state(sock):
    resp = send_cmd(sock, "STATE")
    if not resp.startswith("POS "):
        return None
    vals = resp[4:].split()
    return {n: float(v) for n, v in zip(JOINT_NAMES, vals)}

def main():
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(5.0)
    try:
        sock.connect(SOCK_PATH)
    except Exception as e:
        print(f"Cannot connect to {SOCK_PATH}: {e}")
        sys.exit(1)

    initial = read_state(sock)
    print(f"Initial state: {initial}")

    # Step 1: Send CMD to move shoulder_pan to 1.0 (simulate trajectory controller)
    target_traj = 1.0
    vals = [f"{target_traj if n == 'shoulder_pan' else initial.get(n, 0.0):.6f}"
            for n in JOINT_NAMES]
    cmd = "CMD " + " ".join(vals)
    print(f"\n[1] Sending CMD (trajectory target): shoulder_pan -> {target_traj}")
    resp = send_cmd(sock, cmd)
    print(f"    Response: {resp}")

    # Step 2: Wait briefly for CMD to take effect
    time.sleep(0.5)
    mid_state = read_state(sock)
    print(f"    State after 0.5s: shoulder_pan={mid_state['shoulder_pan']:.4f}")

    # Step 3: Send DIRECT_CMD to override to 0.3
    target_direct = 0.3
    vals = [f"{target_direct if n == 'shoulder_pan' else initial.get(n, 0.0):.6f}"
            for n in JOINT_NAMES]
    cmd = "DIRECT_CMD " + " ".join(vals)
    print(f"\n[2] Sending DIRECT_CMD (override): shoulder_pan -> {target_direct}")
    resp = send_cmd(sock, cmd)
    print(f"    Response: {resp}")

    # Step 4: Keep sending CMD (simulating 100Hz trajectory controller)
    # and monitor if STATE drifts away from DIRECT_CMD target
    print(f"\n[3] Simulating ongoing CMD at ~10Hz while polling STATE...")
    print(f"    (CMD target: {target_traj}, DIRECT_CMD target: {target_direct})")
    print(f"\n{'Time(ms)':>8s} {'shoulder_pan':>12s} {'vs DIRECT':>10s} {'vs CMD':>10s} Note")
    print("-" * 60)

    readings = []
    t0 = time.time()
    for i in range(100):  # 10 seconds
        # Send CMD every 100ms (simulating trajectory controller)
        vals = [f"{target_traj if n == 'shoulder_pan' else initial.get(n, 0.0):.6f}"
                for n in JOINT_NAMES]
        sock.sendall(("CMD " + " ".join(vals) + "\n").encode())
        sock.recv(256)  # drain ACK

        # Read state
        state = read_state(sock)
        if state:
            readings.append((time.time() - t0, state["shoulder_pan"]))

        # Print every 10th
        if i % 10 == 0 and state:
            t_ms = (time.time() - t0) * 1000
            v = state["shoulder_pan"]
            vs_direct = v - target_direct
            vs_cmd = v - target_traj
            note = ""
            if abs(vs_direct) > 0.05:
                note = "DRIFT toward CMD!"
            elif abs(vs_direct) > 0.01:
                note = "slight drift"
            print(f"{t_ms:8.0f} {v:12.6f} {vs_direct:+10.6f} {vs_cmd:+10.6f} {note}")

        time.sleep(0.1)

    # Results
    if not readings:
        print("\nNo readings collected!")
        sock.close()
        return

    max_drift_from_direct = max(abs(v - target_direct) for _, v in readings)
    final_val = readings[-1][1]

    print(f"\n--- Results ---")
    print(f"CMD target (trajectory):    {target_traj:.6f}")
    print(f"DIRECT_CMD target (agent):  {target_direct:.6f}")
    print(f"Final STATE:                {final_val:.6f}")
    print(f"Drift from DIRECT_CMD:      {final_val - target_direct:+.6f}")
    print(f"Max drift from DIRECT_CMD:  {max_drift_from_direct:.6f}")

    if max_drift_from_direct < 0.01:
        print("\nPASS: DIRECT_CMD holds — no CMD interference")
    elif max_drift_from_direct < 0.05:
        print("\nOK: Minor drift within tolerance")
    else:
        drift_dir = "toward CMD target" if abs(final_val - target_traj) < abs(final_val - target_direct) else "other direction"
        print(f"\nFAIL: CMD overwrites DIRECT_CMD! Drift {drift_dir}")
        print("This confirms the dual-track fix is needed.")

    sock.close()

if __name__ == "__main__":
    main()
