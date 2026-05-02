#!/usr/bin/env python3
"""Pick up the red cube task script."""

import os, sys
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))

import rclpy
from rclpy.executors import MultiThreadedExecutor
import threading

from sim_executor import SimExecutor

def main():
    # Initialize ROS
    if not rclpy.ok():
        rclpy.init()
    
    # Create executor node
    node = SimExecutor()
    exec = MultiThreadedExecutor(num_threads=4)
    exec.add_node(node)
    spin_thread = threading.Thread(target=lambda: exec.spin(), daemon=True)
    spin_thread.start()
    
    # Wait for joints to be ready
    if not node.wait_for_joints(timeout=5.0):
        print("ERROR: MoveIt not ready")
        return
    
    print("=== Step 1: Get current scene ===")
    scene = node.get_scene_state()
    print(f"Scene: {scene}")
    
    print("\n=== Step 2: Add red cube obstacle ===")
    result = node.add_obstacle(
        name="red_cube",
        size=(0.04, 0.04, 0.04),  # 4cm cube
        position=(0.25, 0.0, 0.04),
        shape="box"
    )
    print(f"Add obstacle result: {result}")
    
    # Verify scene
    scene = node.get_scene_state()
    print(f"Updated scene obstacles: {scene.get('obstacles', [])}")
    
    print("\n=== Step 3: Get current state ===")
    state = node.get_current()
    print(f"Current joints: {state}")
    
    print("\n=== Step 4: Plan approach to cube ===")
    # Target joints for pre-grasp position
    target = {
        'shoulder_pan': 0.0,
        'shoulder_lift': -1.5,
        'elbow_flex': 1.8,
        'wrist_flex': -0.5,
        'wrist_roll': 0.0,
        'gripper': 0.6  # Open
    }
    
    success, trajectory = node.plan(target)
    print(f"Plan success: {success}, trajectory points: {len(trajectory.points) if trajectory else 0}")
    
    if success and trajectory:
        print("\n=== Step 5: Execute approach ===")
        exec_result = node.execute_plan(trajectory, target_joints=target)
        print(f"Execute result: {exec_result}")
        
        print("\n=== Step 6: Lower to cube ===")
        lower_target = {
            'shoulder_pan': 0.0,
            'shoulder_lift': -1.2,
            'elbow_flex': 1.5,
            'wrist_flex': -0.3,
            'wrist_roll': 0.0,
            'gripper': 0.6
        }
        success, trajectory = node.plan(lower_target)
        print(f"Lower plan success: {success}")
        if success and trajectory:
            result = node.execute_plan(trajectory, target_joints=lower_target)
            print(f"Lower execute result: {result}")
        
        print("\n=== Step 7: Close gripper ===")
        grip_close = {
            'shoulder_pan': 0.0,
            'shoulder_lift': -1.2,
            'elbow_flex': 1.5,
            'wrist_flex': -0.3,
            'wrist_roll': 0.0,
            'gripper': -0.05  # Closed
        }
        result = node.execute_plan(trajectory, target_joints=grip_close)
        print(f"Gripper close result: {result}")
    else:
        print("Planning failed!")
    
    print("\n=== Task Complete ===")

if __name__ == '__main__':
    main()
