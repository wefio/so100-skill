#!/usr/bin/env python3
"""
Precompute direction-aware IK table for the SO100 workspace.

Version 3: adds OMPL planning validation (plan_valid flag).

Output: ik_table.json (symlink to cached ik_table_{hash}.json)
  Grid key "x_y_z" -> {
    "top":   {"grasp": [3], "pre_grasp": [3], "plan_valid": true},
    "front": {"grasp": [0, 1], "pre_grasp": [0]},
    "left":  {"grasp": [5], "pre_grasp": []},
    "right": {"grasp": [7], "pre_grasp": []},
  }

Phases:
  1. IK solving — for each grid point, check grasp + pre_grasp IK
  2. Planning validation — verify OMPL can plan home→pre_grasp→grasp

Requires MoveIt running: ros2 launch so100_moveit_config demo.launch.py

Usage:
  python3 precompute_ik_table.py
  python3 precompute_ik_table.py --resolution 0.04
  python3 precompute_ik_table.py --force          # ignore cache
  python3 precompute_ik_table.py --no-plan-check  # skip planning validation
  python3 precompute_ik_table.py --dry-run
"""
import copy
import hashlib
import json
import math
import os
import sys
import time
import threading
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed


def _quat_rotate_vec(q, v):
    qx, qy, qz, qw = q
    t = (2.0 * (qy * v[2] - qz * v[1]),
         2.0 * (qz * v[0] - qx * v[2]),
         2.0 * (qx * v[1] - qy * v[0]))
    cx = qy * t[2] - qz * t[1]
    cy = qz * t[0] - qx * t[2]
    cz = qx * t[1] - qy * t[0]
    return (v[0] + qw * t[0] + cx,
            v[1] + qw * t[1] + cy,
            v[2] + qw * t[2] + cz)


FINGER_TIP_OFFSET = 0.08  # meters — same as sim_executor GRASP_CENTER_OFFSET

GRASP_ORIENTATIONS = [
    (0.0,  0.707, 0.0, 0.707),     # 0: 90° around Y  -> approach Y-
    (0.0, -0.707, 0.0, 0.707),     # 1: -90° around Y -> approach Y-
    (-0.707, 0.0, 0.0, 0.707),     # 2: -90° around X -> approach Z+
    (0.707, 0.0, 0.0, 0.707),      # 3: 90° around X  -> approach Z- (top-down)
    (0.0, 0.0, 0.0, 1.0),          # 4: identity       -> approach Y-
    (0.0, 0.0, 0.707, 0.707),      # 5: 90° around Z  -> approach X+
    (1.0, 0.0, 0.0, 0.0),          # 6: 180° around X -> approach Y+
    (0.5, 0.5, -0.5, 0.5),         # 7: compound       -> approach X-
]

APPROACH_DIRECTIONS = {
    "top":   {"vector": ( 0,  0, -1), "oris": [3]},
    "front": {"vector": ( 0, -1,  0), "oris": [0, 1, 4]},
    "left":  {"vector": ( 1,  0,  0), "oris": [5]},
    "right": {"vector": (-1,  0,  0), "oris": [7]},
}

ARM_JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex",
                   "wrist_flex", "wrist_roll"]

WORKSPACE = {
    "x_min": -0.30, "x_max": 0.30,
    "y_min": -0.30, "y_max": -0.01,
    "z_min": 0.02, "z_max": 0.25,
}

OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = "/home/ros/lerobot/src/lerobot/skill/ros/install/so100_hardware/share/so100_hardware/config/so100_sim_visual_urdf.urdf"

DEFAULT_APPROACH_DISTANCE = 0.06


def _grid_key(x, y, z, res):
    gx = round(round(x / res) * res, 4)
    gy = round(round(y / res) * res, 4)
    gz = round(round(z / res) * res, 4)
    return f"{gx:.4f}_{gy:.4f}_{gz:.4f}"


def _config_hash(urdf_path, res, approach_distance, validate_planning):
    """Compute hash of URDF content + parameters for cache key."""
    h = hashlib.md5()
    if os.path.exists(urdf_path):
        with open(urdf_path, "rb") as f:
            h.update(f.read())
    else:
        h.update(urdf_path.encode())
    h.update(f"res={res}".encode())
    h.update(f"dist={approach_distance}".encode())
    h.update(str(WORKSPACE).encode())
    h.update(str([(i, o) for i, o in enumerate(GRASP_ORIENTATIONS)]).encode())
    h.update(str(APPROACH_DIRECTIONS).encode())
    h.update(f"plan={validate_planning}".encode())
    return h.hexdigest()[:12]


def _check_cache(output_dir, config_hash):
    """Check if cached table exists for this config. Returns path or None."""
    cache_path = os.path.join(output_dir, f"ik_table_{config_hash}.json")
    if os.path.exists(cache_path):
        try:
            with open(cache_path) as f:
                data = json.load(f)
            if data.get("version") >= 2 and data.get("table"):
                return cache_path
        except Exception:
            pass
    return None


def _link_cache(output_dir, config_hash):
    """Create ik_table.json symlink to cached file."""
    cache_path = os.path.join(output_dir, f"ik_table_{config_hash}.json")
    link_path = os.path.join(output_dir, "ik_table.json")
    if os.path.islink(link_path):
        os.unlink(link_path)
    elif os.path.exists(link_path):
        os.remove(link_path)
    os.symlink(cache_path, link_path)
    return link_path


def _extract_joints(solution_state, joint_names):
    """Extract arm joint positions from a MoveIt RobotState, ordered by joint_names."""
    js = solution_state.joint_state
    joints = []
    for name in joint_names:
        if name in js.name:
            idx = js.name.index(name)
            joints.append(float(js.position[idx]))
    return joints if len(joints) == len(joint_names) else None


def main():
    parser = argparse.ArgumentParser(description="Precompute direction-aware IK table with planning validation")
    parser.add_argument("--resolution", type=float, default=0.03,
                        help="Grid resolution in meters (default: 3cm)")
    parser.add_argument("--timeout", type=float, default=0.5,
                        help="IK timeout per orientation (default: 0.5s)")
    parser.add_argument("--approach-distance", type=float, default=DEFAULT_APPROACH_DISTANCE,
                        help="Pre-grasp approach distance in meters (default: 6cm)")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--force", action="store_true", help="Ignore cache, force recomputation")
    parser.add_argument("--no-plan-check", action="store_true",
                        help="Skip OMPL planning validation (IK only)")
    parser.add_argument("--plan-time-long", type=float, default=2.0,
                        help="Planning time for home→pre_grasp (default: 2s)")
    parser.add_argument("--plan-time-short", type=float, default=1.0,
                        help="Planning time for pre_grasp→grasp (default: 1s)")
    parser.add_argument("--output-dir", type=str, default=OUTPUT_DIR)
    parser.add_argument("--urdf", type=str, default=URDF_PATH, help="URDF path for cache hashing")
    args = parser.parse_args()

    res = args.resolution
    validate_planning = not args.no_plan_check
    n_cores = 2

    # Count grid points
    xs, ys, zs = [], [], []
    x = WORKSPACE["x_min"]
    while x <= WORKSPACE["x_max"]:
        xs.append(round(x, 4)); x += res
    y = WORKSPACE["y_min"]
    while y <= WORKSPACE["y_max"]:
        ys.append(round(y, 4)); y += res
    z = WORKSPACE["z_min"]
    while z <= WORKSPACE["z_max"]:
        zs.append(round(z, 4)); z += res
    total = len(xs) * len(ys) * len(zs)

    plan_label = "+OMPL" if validate_planning else "IK-only"
    print(f"== SO100 Direction-Aware IK Table ({plan_label}) ==")
    print(f"  Grid: {res*100:.0f}cm, {total} points, {len(APPROACH_DIRECTIONS)} directions")
    print(f"  Approach distance: {args.approach_distance*100:.0f}cm")
    if validate_planning:
        print(f"  Planning validation: home→pre_grasp={args.plan_time_long}s, pre_grasp→grasp={args.plan_time_short}s")
    print(f"  Concurrency: {n_cores} threads")

    if args.dry_run:
        return

    # ── Cache check ───────────────────────────────────────────────────────
    cfg_hash = _config_hash(args.urdf, res, args.approach_distance, validate_planning)
    if not args.force:
        cached = _check_cache(args.output_dir, cfg_hash)
        if cached:
            link = _link_cache(args.output_dir, cfg_hash)
            with open(cached) as f:
                data = json.load(f)
            n_valid = sum(1 for v in data["table"].values()
                         if any(d.get("grasp") and d.get("pre_grasp")
                                for d in v.values() if isinstance(d, dict)))
            n_plan = sum(1 for v in data["table"].values()
                        if any(d.get("plan_valid")
                               for d in v.values() if isinstance(d, dict)))
            print(f"\n  Cache HIT (hash={cfg_hash})")
            print(f"  Loaded: {cached}")
            print(f"  Valid positions: {n_valid}")
            if validate_planning:
                print(f"  Planning-valid: {n_plan}")
            print(f"  Symlink: {link}")
            return
    else:
        print(f"  --force: ignoring cache")

    # ── ROS setup ─────────────────────────────────────────────────────────
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from moveit_msgs.srv import GetPositionIK
    from moveit_msgs.msg import RobotState as MoveItRobotState, Constraints, JointConstraint

    rclpy.init()
    node = rclpy.node.Node("ik_precomputer")
    executor = MultiThreadedExecutor(num_threads=n_cores + 2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=lambda: executor.spin(), daemon=True)
    spin_thread.start()

    ik_cli = node.create_client(GetPositionIK, "/compute_ik")
    if not ik_cli.wait_for_service(timeout_sec=5.0):
        print("ERROR: /compute_ik not available. Is MoveIt running?")
        sys.exit(1)

    # Planning service (created regardless, used only if validate_planning)
    try:
        from moveit_msgs.srv import GetMotionPlan
        plan_cli = node.create_client(GetMotionPlan, "/plan_kinematic_path")
        plan_available = plan_cli.wait_for_service(timeout_sec=3.0)
    except ImportError:
        plan_cli = None
        plan_available = False

    if validate_planning and not plan_available:
        print("WARNING: /plan_kinematic_path not available, disabling planning validation")
        validate_planning = False

    seed_state = MoveItRobotState()
    seed_state.joint_state.name = ARM_JOINT_NAMES + ["gripper"]
    seed_state.joint_state.position = [0.0] * 5 + [0.0]

    lock = threading.Lock()
    ik_call_count = [0]
    plan_call_count = [0]

    # ── Phase 1: IK solving ────────────────────────────────────────────────

    def _solve_ik(target_pos, ori_idx):
        """Thread-safe IK call. Returns (success, joints_list_or_None)."""
        qx, qy, qz, qw = GRASP_ORIENTATIONS[ori_idx]
        offset = _quat_rotate_vec((qx, qy, qz, qw), (0, -FINGER_TIP_OFFSET, 0))
        jaw = (target_pos[0] - offset[0],
               target_pos[1] - offset[1],
               target_pos[2] - offset[2])

        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.robot_state = seed_state
        req.ik_request.avoid_collisions = False
        req.ik_request.timeout.sec = int(args.timeout)
        req.ik_request.timeout.nanosec = int((args.timeout % 1) * 1e9)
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

        def on_done(f, _ref=result_ref):
            _ref[0] = f.result()
            done.set()

        with lock:
            fut = ik_cli.call_async(req)
            ik_call_count[0] += 1
        fut.add_done_callback(on_done)
        done.wait(timeout=args.timeout + 2.0)

        if result_ref[0] and result_ref[0].error_code.val == 1:
            joints = _extract_joints(result_ref[0].solution, ARM_JOINT_NAMES)
            return True, joints
        return False, None

    def _process_point(x, y, z):
        """Compute IK for one grid point across all directions.
        Returns (key, entry, joint_solutions)."""
        grasp_pos = (x, y, z)
        entry = {}
        joint_solutions = {}

        for dir_name, dir_info in APPROACH_DIRECTIONS.items():
            vx, vy, vz = dir_info["vector"]
            dist = args.approach_distance
            pre_grasp_pos = (
                x - vx * dist,
                y - vy * dist,
                z - vz * dist,
            )

            # Grasp IK
            grasp_results = {}
            with ThreadPoolExecutor(max_workers=len(dir_info["oris"])) as pool:
                futures = {pool.submit(_solve_ik, grasp_pos, oi): oi
                           for oi in dir_info["oris"]}
                for fut in as_completed(futures):
                    oi = futures[fut]
                    grasp_results[oi] = fut.result()

            grasp_oris = [oi for oi, (ok, _) in grasp_results.items() if ok]
            grasp_joints = {oi: j for oi, (ok, j) in grasp_results.items() if ok and j}

            # Pre-grasp IK (only for valid grasp orientations)
            pre_grasp_oris = []
            pre_grasp_joints = {}
            if grasp_oris:
                pg_results = {}
                with ThreadPoolExecutor(max_workers=len(grasp_oris)) as pool:
                    futures = {pool.submit(_solve_ik, pre_grasp_pos, oi): oi
                               for oi in grasp_oris}
                    for fut in as_completed(futures):
                        oi = futures[fut]
                        pg_results[oi] = fut.result()
                pre_grasp_oris = [oi for oi, (ok, _) in pg_results.items() if ok]
                pre_grasp_joints = {oi: j for oi, (ok, j) in pg_results.items() if ok and j}

            entry[dir_name] = {
                "grasp": grasp_oris,
                "pre_grasp": pre_grasp_oris,
            }

            if grasp_joints or pre_grasp_joints:
                joint_solutions[dir_name] = {
                    "grasp": grasp_joints,
                    "pre_grasp": pre_grasp_joints,
                }

        return _grid_key(x, y, z, res), entry, joint_solutions

    print(f"\n  Phase 1: IK solving (hash={cfg_hash})...\n")

    table = {}
    joint_solutions_map = {}
    t_start = time.time()
    processed = [0]

    with ThreadPoolExecutor(max_workers=n_cores) as pool:
        futures = {}
        for x in xs:
            for y in ys:
                for z in zs:
                    fut = pool.submit(_process_point, x, y, z)
                    futures[fut] = (x, y, z)

        for fut in as_completed(futures):
            key, entry, js = fut.result()
            table[key] = entry
            if js:
                joint_solutions_map[key] = js
            processed[0] += 1

            if processed[0] % 50 == 0 or processed[0] == total:
                elapsed = time.time() - t_start
                rate = processed[0] / elapsed if elapsed > 0 else 0
                any_grasp = sum(1 for v in table.values()
                               if any(d["grasp"] for d in v.values()
                                      if isinstance(d, dict)))
                fully_valid = sum(1 for v in table.values()
                                if any(d.get("grasp") and d.get("pre_grasp")
                                       for d in v.values()
                                       if isinstance(d, dict)))
                eta = (total - processed[0]) / rate if rate > 0 else 0
                print(f"  {processed[0]}/{total} "
                      f"(grasp={any_grasp}, full={fully_valid}, "
                      f"{rate:.1f} pts/s, ETA {eta:.0f}s) "
                      f"[IK calls: {ik_call_count[0]}]")

    phase1_time = time.time() - t_start
    fully_valid = sum(1 for v in table.values()
                     if any(d.get("grasp") and d.get("pre_grasp")
                            for d in v.values() if isinstance(d, dict)))
    print(f"\n  Phase 1 done: {phase1_time:.1f}s, {ik_call_count[0]} IK calls, {fully_valid} valid points")

    # ── Phase 2: Planning validation ──────────────────────────────────────

    plan_valid_total = 0
    plan_valid_per_dir = {d: 0 for d in APPROACH_DIRECTIONS}

    if validate_planning:
        from moveit_msgs.srv import GetMotionPlan

        home_joints = [0.0] * 5

        def _plan_to_joints(start_joints, goal_joints, planning_time):
            """Plan from start to goal in joint space. Returns True if success."""
            req = GetMotionPlan.Request()
            req.motion_plan_request.group_name = "arm"

            # Start state
            start_rs = MoveItRobotState()
            start_rs.joint_state.name = list(ARM_JOINT_NAMES) + ["gripper"]
            start_rs.joint_state.position = list(start_joints) + [0.0]
            req.motion_plan_request.start_state = start_rs

            # Goal: joint constraints
            goal = Constraints()
            for name, value in zip(ARM_JOINT_NAMES, goal_joints):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(value)
                jc.tolerance_above = 0.01
                jc.tolerance_below = 0.01
                jc.weight = 1.0
                goal.joint_constraints.append(jc)
            req.motion_plan_request.goal_constraints = [goal]

            req.motion_plan_request.planner_id = "RRTConnect"
            req.motion_plan_request.num_planning_attempts = 1
            req.motion_plan_request.allowed_planning_time = planning_time

            done_evt = threading.Event()
            result_ref = [None]
            def on_plan_done(f):
                result_ref[0] = f.result()
                done_evt.set()

            with lock:
                fut = plan_cli.call_async(req)
                plan_call_count[0] += 1
            fut.add_done_callback(on_plan_done)
            done_evt.wait(timeout=planning_time + 3.0)

            if result_ref[0] is None:
                return False
            resp = result_ref[0]
            if hasattr(resp, 'motion_plan_response'):
                return resp.motion_plan_response.error_code.val == 1
            return False

        # Collect points to validate
        points_to_validate = []
        for key, dirs in table.items():
            js = joint_solutions_map.get(key, {})
            for dir_name, dir_data in dirs.items():
                if not isinstance(dir_data, dict):
                    continue
                if not dir_data.get("grasp") or not dir_data.get("pre_grasp"):
                    continue
                dir_js = js.get(dir_name, {})
                # Pick first valid pre_grasp orientation that has joint solution
                for pg_ori in dir_data["pre_grasp"]:
                    if pg_ori in dir_js.get("pre_grasp", {}):
                        g_ori = dir_data["grasp"][0]
                        if g_ori in dir_js.get("grasp", {}):
                            points_to_validate.append(
                                (key, dir_name, g_ori, pg_ori,
                                 dir_js["grasp"][g_ori],
                                 dir_js["pre_grasp"][pg_ori]))
                        break

        n_to_validate = len(points_to_validate)
        print(f"\n  Phase 2: Planning validation ({n_to_validate} direction-points)...")
        print(f"    home→pre_grasp: {args.plan_time_long}s, pre_grasp→grasp: {args.plan_time_short}s\n")

        t_plan_start = time.time()
        for idx, (key, dir_name, g_ori, pg_ori,
                  grasp_j, pre_grasp_j) in enumerate(points_to_validate):
            # Plan home → pre_grasp
            ok1 = _plan_to_joints(home_joints, pre_grasp_j, args.plan_time_long)

            # Plan pre_grasp → grasp
            ok2 = False
            if ok1:
                ok2 = _plan_to_joints(pre_grasp_j, grasp_j, args.plan_time_short)

            if ok1 and ok2:
                table[key][dir_name]["plan_valid"] = True
                plan_valid_total += 1
                plan_valid_per_dir[dir_name] += 1

            if (idx + 1) % 20 == 0 or idx + 1 == n_to_validate:
                elapsed = time.time() - t_plan_start
                rate = (idx + 1) / elapsed if elapsed > 0 else 0
                eta = (n_to_validate - idx - 1) / rate if rate > 0 else 0
                print(f"  {idx+1}/{n_to_validate} "
                      f"(valid={plan_valid_total}, "
                      f"{rate:.1f} pts/s, ETA {eta:.0f}s) "
                      f"[Plan calls: {plan_call_count[0]}]")

        phase2_time = time.time() - t_plan_start
        print(f"\n  Phase 2 done: {phase2_time:.1f}s, {plan_call_count[0]} plan calls, "
              f"{plan_valid_total} planning-valid")
    else:
        print(f"\n  Phase 2: SKIPPED (--no-plan-check)")

    # ── Stats ─────────────────────────────────────────────────────────────
    any_grasp = 0
    fully_valid = 0
    dir_stats = {d: {"grasp": 0, "pre_grasp": 0, "plan_valid": 0} for d in APPROACH_DIRECTIONS}
    for v in table.values():
        has_any = False
        has_full = False
        for d in APPROACH_DIRECTIONS:
            if v[d]["grasp"]:
                dir_stats[d]["grasp"] += 1
                has_any = True
            if v[d]["grasp"] and v[d]["pre_grasp"]:
                dir_stats[d]["pre_grasp"] += 1
                has_full = True
            if v[d].get("plan_valid"):
                dir_stats[d]["plan_valid"] += 1
        if has_any:
            any_grasp += 1
        if has_full:
            fully_valid += 1

    # ── Save ──────────────────────────────────────────────────────────────
    cache_path = os.path.join(args.output_dir, f"ik_table_{cfg_hash}.json")
    with open(cache_path, "w") as f:
        json.dump({
            "version": 3 if validate_planning else 2,
            "config_hash": cfg_hash,
            "resolution": res,
            "workspace": WORKSPACE,
            "n_orientations": len(GRASP_ORIENTATIONS),
            "approach_distance": args.approach_distance,
            "approach_directions": {k: v["vector"] for k, v in APPROACH_DIRECTIONS.items()},
            "planning_validated": validate_planning,
            "table": table,
        }, f, separators=(",", ":"))

    link_path = _link_cache(args.output_dir, cfg_hash)

    total_time = time.time() - t_start
    print(f"\n{'='*60}")
    print(f"Done in {total_time:.1f}s (IK: {phase1_time:.1f}s"
          + (f", Plan: {phase2_time:.1f}s)" if validate_planning else ")"))
    print(f"IK calls: {ik_call_count[0]}"
          + (f", Plan calls: {plan_call_count[0]}" if validate_planning else ""))
    print(f"Any grasp: {any_grasp}/{total} ({any_grasp/total*100:.1f}%)")
    print(f"Full (grasp+pre_grasp): {fully_valid}/{total} ({fully_valid/total*100:.1f}%)")
    if validate_planning:
        print(f"Planning-valid: {plan_valid_total}/{total} ({plan_valid_total/total*100:.1f}%)")
    print(f"\nPer direction:")
    for d in APPROACH_DIRECTIONS:
        gs = dir_stats[d]["grasp"]
        pg = dir_stats[d]["pre_grasp"]
        pv = dir_stats[d]["plan_valid"]
        line = f"  {d:6s}: grasp={gs:4d} ({gs/total*100:.1f}%), pre_grasp={pg:4d} ({pg/total*100:.1f}%)"
        if validate_planning:
            line += f", plan_valid={pv:4d} ({pv/total*100:.1f}%)"
        print(line)
    print(f"\nCache: {cache_path}")
    print(f"Symlink: {link_path}")
    print(f"{'='*60}")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
