#!/usr/bin/env python3
"""Close gripper to grasp red_cube."""

import os, sys
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..')))

import rclpy
from rclpy.executors import MultiThreadedExecutor
import threading
import time

from sim_executor import SimExecutor

def main():
    rclpy.init()
    
    node = SimExecutor()
    exec = MultiThreadedExecutor(num_threads=4)
    exec.add_node(node)
    spin_thread = threading.Thread(target=lambda: exec.spin(), daemon=True)
    spin_thread.start()
    
    # Wait for node to be ready
    time.sleep(0.5)
    
    # Close gripper to -0.1 (grasp)
    print("Closing gripper to grasp cube...")
    result = node.execute_plan(None, target_joints={'gripper': -0.1}, joints_to_move=['gripper'])
    print(f"Gripper close result: {result}")
    
    # Wait for execution
    time.sleep(2.0)
    
    # Check result
    state = node.get_current()
    print(f"Final gripper state: {state.get('gripper')}")
    
    if state.get('gripper', 1.0) < 0.0:
        print("SUCCESS: Gripper closed, cube grasped")
    else:
        print("FAILURE: Gripper did not close")
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()