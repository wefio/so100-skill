#!/usr/bin/env python3
"""Test DIRECT_CMD vs CMD race condition.

Sends a DIRECT_CMD, then immediately reads STATE multiple times
to check if the trajectory controller's CMD overwrites the target.

If the bug exists: STATE will drift back toward the CMD target.
If dual-track is working: STATE stays at DIRECT_CMD target.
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

    # 1. Read current state
    initial = read_state(sock)
    print(f"Current state: {initial}")

    # 2. Send DIRECT_CMD to move shoulder_pan to a specific value
    target_pan = round(initial["shoulder_pan"] + 0.5, 4)
    vals = [f"{target_pan if n == 'shoulder_pan' else initial.get(n, 0.0):.6f}"
            for n in JOINT_NAMES]
    cmd = "DIRECT_CMD " + " ".join(vals)
    print(f"\nSending DIRECT_CMD: shoulder_pan -> {target_pan}")
    resp = send_cmd(sock, cmd)
    print(f"  Response: {resp}")

    # 3. Poll STATE rapidly for 5 seconds to detect CMD overwrite
    print(f"\nPolling STATE for 5s (watch for shoulder_pan drift)...")
    readings = []
    t0 = time.time()
    for i in range(50):  # 50 reads over 5s
        state = read_state(sock)
        if state:
            readings.append((time.time() - t0, state["shoulder_pan"]))
        time.sleep(0.1)

    # 4. Report
    print(f"\n{'Time(s)':>8s} {'shoulder_pan':>12s} {'drift':>10s}")
    print("-" * 35)
    first_val = readings[0][1] if readings else target_pan
    for t, v in readings[::5]:  # every 5th reading
        drift = v - target_pan
        marker = " <<< DRIFT" if abs(drift) > 0.05 else ""
        print(f"{t:8.2f} {v:12.6f} {drift:+10.6f}{marker}")

    # 5. Verdict
    max_drift = max(abs(v - target_pan) for _, v in readings)
    final_val = readings[-1][1] if readings else target_pan

    print(f"\n--- Results ---")
    print(f"Target:    {target_pan:.6f}")
    print(f"First:     {first_val:.6f} (drift: {first_val - target_pan:+.6f})")
    print(f"Final:     {final_val:.6f} (drift: {final_val - target_pan:+.6f})")
    print(f"Max drift: {max_drift:.6f} rad")

    if max_drift < 0.01:
        print("PASS: No CMD/DIRECT_CMD race detected")
    elif max_drift < 0.05:
        print("OK: Minor drift (within tolerance)")
    else:
        print("FAIL: CMD overwrites DIRECT_CMD! Dual-track fix needed.")

    sock.close()

if __name__ == "__main__":
    main()
