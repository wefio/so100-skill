#!/usr/bin/env python3
"""
Precompute dexterous workspace for the SO100 arm using MoveIt IK.

Tests ALL 8 grasp orientations at every grid point. For each valid orientation,
records grasp + pre_grasp success and the approach vector.

Output: workspace.json — position → {ori_idx: {grasp, pre_grasp}, dexterity}

Usage:
  # Requires MoveIt running:
  ros2 launch so100_hardware so100_hardware.launch.py use_hardware:=false
  python3 precompute_workspace.py
  python3 precompute_workspace.py --force
"""
import hashlib
import json
import math
import os
import sys
import time
import threading
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed

HERE = os.path.dirname(os.path.abspath(__file__))

WORKSPACE = {
    "x_min": 0.02, "x_max": 0.30,
    "y_min": -0.30, "y_max": -0.01,
    "z_min": 0.02, "z_max": 0.25,
}

DEFAULT_RESOLUTION = 0.03
DEFAULT_APPROACH_DISTANCE = 0.06
IK_TIMEOUT = 0.3

GRASP_ORIENTATIONS = [
    (0.0,  0.707, 0.0, 0.707),     # 0: 90° Y   → approach Y-
    (0.0, -0.707, 0.0, 0.707),     # 1: -90° Y  → approach Y-
    (-0.707, 0.0, 0.0, 0.707),     # 2: -90° X  → approach Z+
    (0.707, 0.0, 0.0, 0.707),      # 3: 90° X   → approach Z- (top-down)
    (0.0, 0.0, 0.0, 1.0),          # 4: identity → approach Y-
    (0.0, 0.0, 0.707, 0.707),      # 5: 90° Z   → approach X+
    (1.0, 0.0, 0.0, 0.0),          # 6: 180° X  → approach Y+
    (0.5, 0.5, -0.5, 0.5),         # 7: compound→ approach X-
]

ARM_JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex",
                   "wrist_flex", "wrist_roll"]
FINGER_TIP_OFFSET = 0.08


def _quat_rotate_vec(q, v):
    qx, qy, qz, qw = q
    t = (2.0*(qy*v[2]-qz*v[1]), 2.0*(qz*v[0]-qx*v[2]), 2.0*(qx*v[1]-qy*v[0]))
    cx, cy, cz = qy*t[2]-qz*t[1], qz*t[0]-qx*t[2], qx*t[1]-qy*t[0]
    return (v[0]+qw*t[0]+cx, v[1]+qw*t[1]+cy, v[2]+qw*t[2]+cz)


def _grid_key(x, y, z, res):
    return f"{round(round(x/res)*res,4):.4f}_{round(round(y/res)*res,4):.4f}_{round(round(z/res)*res,4):.4f}"


def _config_hash(res, approach_distance):
    h = hashlib.md5()
    h.update(f"res={res}".encode())
    h.update(f"dist={approach_distance}".encode())
    h.update(str(WORKSPACE).encode())
    h.update(str(GRASP_ORIENTATIONS).encode())
    return h.hexdigest()[:12]


def main():
    parser = argparse.ArgumentParser(description="Precompute SO100 dexterous workspace (MoveIt)")
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION)
    parser.add_argument("--approach-distance", type=float, default=DEFAULT_APPROACH_DISTANCE)
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--output-dir", type=str, default=HERE)
    args = parser.parse_args()

    res = args.resolution

    # Grid
    xs, ys, zs = [], [], []
    v = WORKSPACE["x_min"]
    while v <= WORKSPACE["x_max"] + 1e-9:
        xs.append(round(v, 4)); v += res
    v = WORKSPACE["y_min"]
    while v <= WORKSPACE["y_max"] + 1e-9:
        ys.append(round(v, 4)); v += res
    v = WORKSPACE["z_min"]
    while v <= WORKSPACE["z_max"] + 1e-9:
        zs.append(round(v, 4)); v += res
    total = len(xs) * len(ys) * len(zs)

    # Approach vectors
    ori_approach = [_quat_rotate_vec(q, (0, -1, 0)) for q in GRASP_ORIENTATIONS]

    print(f"== SO100 Dexterous Workspace (MoveIt) ==")
    print(f"  Grid: {res*100:.0f}cm, {total} points")
    print(f"  Orientations: {len(GRASP_ORIENTATIONS)}")
    print(f"  Approach distance: {args.approach_distance*100:.0f}cm")

    # Cache check
    cfg_hash = _config_hash(res, args.approach_distance)
    cache_path = os.path.join(args.output_dir, f"workspace_{cfg_hash}.json")
    link_path = os.path.join(args.output_dir, "workspace.json")

    if not args.force and os.path.exists(cache_path):
        try:
            with open(cache_path) as f:
                data = json.load(f)
            if data.get("version") == 3:
                n_valid = sum(1 for v in data["table"].values() if v.get("dexterity", 0) > 0)
                if os.path.islink(link_path):
                    os.unlink(link_path)
                elif os.path.exists(link_path):
                    os.remove(link_path)
                os.symlink(cache_path, link_path)
                print(f"\n  Cache HIT (hash={cfg_hash})")
                print(f"  Valid positions: {n_valid}")
                return
        except Exception:
            pass

    # ── ROS setup ────────────────────────────────────────────────────────────
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from moveit_msgs.srv import GetPositionIK
    from moveit_msgs.msg import RobotState as MoveItRobotState

    rclpy.init()
    node = Node("workspace_precomputer")
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=lambda: executor.spin(), daemon=True)
    spin_thread.start()

    cli = node.create_client(GetPositionIK, "/compute_ik")
    if not cli.wait_for_service(timeout_sec=5.0):
        print("ERROR: /compute_ik not available. Start MoveIt first.")
        sys.exit(1)

    seed_state = MoveItRobotState()
    seed_state.joint_state.name = ARM_JOINT_NAMES + ["gripper"]
    seed_state.joint_state.position = [0.0] * 6

    lock = threading.Lock()
    ik_count = [0]

    def _solve_ik(target_pos, quat):
        """Thread-safe IK call. Returns True if solvable."""
        offset = _quat_rotate_vec(quat, (0, -FINGER_TIP_OFFSET, 0))
        jaw = (target_pos[0] - offset[0], target_pos[1] - offset[1], target_pos[2] - offset[2])
        qx, qy, qz, qw = quat

        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.robot_state = seed_state
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = int(IK_TIMEOUT)
        req.ik_request.timeout.nanosec = int((IK_TIMEOUT % 1) * 1e9)
        req.ik_request.pose_stamped.header.frame_id = "world"
        req.ik_request.pose_stamped.header.stamp = node.get_clock().now().to_msg()
        req.ik_request.pose_stamped.pose.position.x = float(jaw[0])
        req.ik_request.pose_stamped.pose.position.y = float(jaw[1])
        req.ik_request.pose_stamped.pose.position.z = float(jaw[2])
        req.ik_request.pose_stamped.pose.orientation.x = float(qx)
        req.ik_request.pose_stamped.pose.orientation.y = float(qy)
        req.ik_request.pose_stamped.pose.orientation.z = float(qz)
        req.ik_request.pose_stamped.pose.orientation.w = float(qw)

        done = threading.Event()
        result_ref = [None]
        def on_done(f):
            result_ref[0] = f.result()
            done.set()

        with lock:
            fut = cli.call_async(req)
            ik_count[0] += 1
        fut.add_done_callback(on_done)
        done.wait(timeout=IK_TIMEOUT + 1.0)
        return result_ref[0] and result_ref[0].error_code.val == 1

    # ── Process grid ─────────────────────────────────────────────────────────
    print(f"\n  Computing (hash={cfg_hash})...\n")
    t_start = time.time()
    table = {}
    processed = [0]

    def _process_point(xyz):
        x, y, z = xyz
        grasp_pos = (x, y, z)
        entry = {}
        dexterity = 0

        for oi, quat in enumerate(GRASP_ORIENTATIONS):
            grasp_ok = _solve_ik(grasp_pos, quat)

            pre_grasp_ok = False
            if grasp_ok:
                av = ori_approach[oi]
                pg = (x - av[0] * args.approach_distance,
                      y - av[1] * args.approach_distance,
                      z - av[2] * args.approach_distance)
                pre_grasp_ok = _solve_ik(pg, quat)

            entry[str(oi)] = {"grasp": grasp_ok, "pre_grasp": pre_grasp_ok}
            if pre_grasp_ok:
                dexterity += 1

        entry["dexterity"] = dexterity
        return _grid_key(x, y, z, res), entry

    points = [(x, y, z) for x in xs for y in ys for z in zs]

    with ThreadPoolExecutor(max_workers=2) as pool:
        futures = {pool.submit(_process_point, p): p for p in points}
        for fut in as_completed(futures):
            key, entry = fut.result()
            table[key] = entry
            processed[0] += 1

            if processed[0] % 50 == 0 or processed[0] == total:
                elapsed = time.time() - t_start
                rate = processed[0] / elapsed if elapsed > 0 else 0
                n_valid = sum(1 for v in table.values() if v.get("dexterity", 0) > 0)
                max_dex = max((v.get("dexterity", 0) for v in table.values()), default=0)
                eta = (total - processed[0]) / rate if rate > 0 else 0
                print(f"  {processed[0]}/{total} "
                      f"(valid={n_valid}, max_dex={max_dex}, "
                      f"{rate:.1f} pts/s, ETA {eta:.0f}s) [IK: {ik_count[0]}]")

    elapsed = time.time() - t_start

    # Stats
    n_valid = sum(1 for v in table.values() if v.get("dexterity", 0) > 0)
    max_dex = max((v.get("dexterity", 0) for v in table.values()), default=0)
    avg_dex = sum(v.get("dexterity", 0) for v in table.values()) / max(len(table), 1)

    ori_grasp = [0] * len(GRASP_ORIENTATIONS)
    ori_pg = [0] * len(GRASP_ORIENTATIONS)
    for v in table.values():
        for oi in range(len(GRASP_ORIENTATIONS)):
            info = v.get(str(oi), {})
            if info.get("grasp"):
                ori_grasp[oi] += 1
            if info.get("pre_grasp"):
                ori_pg[oi] += 1

    # Save
    with open(cache_path, "w") as f:
        json.dump({
            "version": 3,
            "config_hash": cfg_hash,
            "resolution": res,
            "workspace": WORKSPACE,
            "n_orientations": len(GRASP_ORIENTATIONS),
            "approach_distance": args.approach_distance,
            "orientations": [
                {"id": i, "quat": list(q), "approach_vector": list(ori_approach[i])}
                for i, q in enumerate(GRASP_ORIENTATIONS)
            ],
            "table": table,
        }, f, separators=(",", ":"))

    if os.path.islink(link_path):
        os.unlink(link_path)
    elif os.path.exists(link_path):
        os.remove(link_path)
    os.symlink(cache_path, link_path)

    print(f"\n{'='*60}")
    print(f"Done in {elapsed:.1f}s ({ik_count[0]} IK calls)")
    print(f"Valid (dexterity>0): {n_valid}/{total} ({n_valid/total*100:.1f}%)")
    print(f"Max dexterity: {max_dex}, Average: {avg_dex:.1f}")
    print(f"\nPer orientation:")
    for oi in range(len(GRASP_ORIENTATIONS)):
        av = ori_approach[oi]
        print(f"  ori {oi}: approach=({av[0]:+.2f},{av[1]:+.2f},{av[2]:+.2f}) "
              f"grasp={ori_grasp[oi]:4d}({ori_grasp[oi]/total*100:4.1f}%) "
              f"pre_grasp={ori_pg[oi]:4d}({ori_pg[oi]/total*100:4.1f}%)")
    print(f"\nCache: {cache_path}")
    print(f"Symlink: {link_path}")
    print(f"{'='*60}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
