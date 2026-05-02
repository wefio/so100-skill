---
name: so100_arm
description: Control the SO100 robot arm - grasp objects, plan with MoveIt, execute on hardware
keywords: so100, arm, robot, grasp, move, cube, pick
---

# SO100 Arm Skill

## Tools

| Tool | Actions | Purpose |
|------|---------|---------|
| `so100_sense` | get_state, get_cube_state, get_scene | Read arm joints, cube position, scene |
| `so100_move` | compute_ik, plan, execute, grasp_pipeline | IK solve, motion plan, execute, full pick+place |
| `so100_grasp` | cube_attach, cube_grasp, cube_release | Register/attach/release cube in MoveIt |
| `so100_scene` | add_obstacle, remove_obstacle | Manage collision objects |
| `so100_verify` | verify_grasp, verify_pose, record_episode | Check grasp state, record training data |
| `so100_distance` | (auto) | EE-to-cube distance + direction |
| `so100_screenshot` | (auto) | RViz visual feedback |

## Parallel Tool Calling

Independent tools can run in one batch:

**OK to parallel:**
- `so100_sense` + `so100_move` — sense cube state while computing IK
- `so100_distance` + `so100_screenshot` — distance + visual

**Must be sequential (output → input dependency):**
- `compute_ik` → `plan` → `execute`
- `cube_attach` → `cube_grasp`
- `plan` → `execute`

---

## grasp_pipeline — USE THIS FIRST

**ALWAYS try `grasp_pipeline` before any manual steps.** It has a built-in state machine with auto-retry, direction fallback, re-sensing, and pose correction. It rarely fails where manual steps succeed.

### Pick only:
```json
{"action": "grasp_pipeline", "cube_name": "red_cube", "approach_direction": "top"}
```

### Pick + Place (ONE call):
```json
{"action": "grasp_pipeline", "cube_name": "red_cube", "approach_direction": "top", "place_position": [0.15, -0.10, 0.05]}
```

### Internal phases (handled automatically):
1. SENSE — get cube position
2. ATTACH — register cube in MoveIt scene
3. PRE-GRASP — compute_ik (with approach distance) → plan → execute
4. DESCEND — compute_ik (grasp pos) → plan → execute
5. GRASP — close gripper → cube_grasp
6. VERIFY — verify_grasp (auto-retry up to 3x)
7. RETREAT — lift arm
8. PLACE (optional) — move to target → descend → cube_release → open → retreat

**On failure**: check `diagnostics` field, change `approach_direction` and retry. Do NOT fall back to manual steps unless grasp_pipeline fails after trying 2+ different directions.

---

## Manual Grasp (ONLY if grasp_pipeline exhausted all retries)

```
1. so100_sense(action="get_cube_state", cube_name="red_cube")        → position
2. so100_grasp(action="cube_attach", cube_name="red_cube")           → register in MoveIt
3. so100_move(action="compute_ik", position=[x,y,z], approach_direction="top", approach_distance=0.06)  → pre-grasp IK
4. so100_move(action="plan", joints={...}) + so100_move(action="execute")                                 → move to pre-grasp
5. so100_move(action="compute_ik", position=[x,y,z], approach_direction="top", approach_distance=0.0)    → approach IK (MANDATORY)
6. so100_move(action="plan", joints={...}) + so100_move(action="execute")                                 → approach to cube
7. so100_move(action="plan", joints={gripper: -0.05}) + so100_move(action="execute", joints_to_move=["gripper"]) → close gripper
8. so100_grasp(action="cube_grasp", cube_name="red_cube")            → attach to gripper
9. so100_verify(action="verify_grasp", cube_name="red_cube")          → confirm (must be < 3cm)
10. so100_move(action="plan", joints={...lift...}) + so100_move(action="execute")                        → retreat
```
Note: approach_direction can be "top", "front", "left", or "right" — pick the best one for the cube position.

---

## compute_ik — Batch Attempts

Try multiple directions + distances in one call:
```json
{
  "action": "compute_ik",
  "position": [0.15, -0.10, 0.05],
  "attempts": [
    {"direction": "top",   "distance": 0.06},
    {"direction": "top",   "distance": 0.0},
    {"direction": "left",  "distance": 0.0},
    {"direction": "right", "distance": 0.0}
  ]
}
```
Returns first success + all attempt results in `all_attempts`. Without `attempts`, uses default auto-degrade (top→front→left→right, distance descending).

### Approach directions:

| direction | description | pre-grasp offset |
|-----------|------------|-----------------|
| top    | gripper down, vertical descent | Z + distance |
| front  | gripper horizontal, reach forward (-Y) | Y + distance |
| left   | gripper horizontal, reach +X | X - distance |
| right  | gripper horizontal, reach -X | X + distance |

**approach_distance=0** = grasp position (no offset). **approach_distance=0.06** = 6cm above (or along approach vector).

---

## Joint Format

```json
{"shoulder_pan": 0.0, "shoulder_lift": 1.0, "elbow_flex": -0.5, "wrist_flex": -0.5, "wrist_roll": 0.0, "gripper": 0.50}
```
- unit: URDF radians
- gripper: -0.05 closed, 0.70 fully open

---

## Scoring: Only Grasping Scores Points

**TASK COMPLETION = cube_grasp success + verify_grasp PASSED.**

- **0 points** if the arm never reaches the cube (EE too far from cube)
- **0 points** if you close gripper at pre-grasp position without approaching
- **0 points** if you skip approach_distance=0.0 (approach to cube)
- **Full points** only when verify_grasp returns PASSED with EE-cube distance ≤ 0.01m

**The mandatory sequence for grasping (no shortcuts):**
1. `get_cube_state` → get cube position [x,y,z]
2. `cube_attach` → register cube in MoveIt scene
3. `compute_ik` with approach_direction, approach_distance=0.06 → pre-grasp
4. `plan` + `execute` → move to pre-grasp position
5. **`compute_ik` with approach_distance=0.0** → approach to cube (MANDATORY — do NOT skip)
6. `plan` + `execute` → move to cube
7. `plan` + `execute` with gripper=-0.05 → close gripper manually at cube
8. `cube_grasp` → attach cube to gripper → score points

**Why step #5 is critical:** Pre-grasp is 6cm away from cube along approach direction. cube_grasp checks EE-cube distance (must be < 3cm). If you skip, EE is 6cm away = grasp fails = 0 points.

## Key Rules

1. **grasp_pipeline FIRST, always.** It handles the entire pick+place flow.
2. compute_ik before plan — never guess joint angles.
3. **approach_distance=0.0 is the approach step.** Do NOT skip it.
4. Close gripper manually (gripper=-0.05) after reaching cube, before cube_grasp.
5. verify_grasp after cube_grasp to confirm and earn points.
6. cube_grasp after reaching cube; cube_release before opening.
7. Arm moves away before opening gripper (avoid collision).
8. Use `attempts` batch in compute_ik to avoid multiple round-trips.
9. Home position: all zeros is at joint limit (shoulder_lift=0). Safe home: shoulder_lift=0.3.

## Error Recovery

| error | action |
|-------|--------|
| IK failed | change approach_direction, adjust position ±2cm, or use attempts batch |
| Plan failed (Catastrophic) | position likely unreachable — shift target ±3cm, try different direction |
| cube_grasp FAILED (too far) | arm didn't reach target — compute_ik with approach_distance=0 and re-execute |
| verify_grasp FAILED | close gripper tighter (-0.05), check EE position |
| collision | move arm away first, then re-plan |
