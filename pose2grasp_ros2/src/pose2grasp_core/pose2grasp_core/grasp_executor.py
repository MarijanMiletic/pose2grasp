#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import os
import sys
import json
from ament_index_python.packages import get_package_share_directory

from pose2grasp_core.utils import RobotController

# Constants
POSE_FILENAME = "pose_result.txt"
OBJECT_FILENAME = "object_data.json"
HOME_POSE_JOINTS = np.deg2rad([-89, -6, -140, -54, 91, 45]).tolist()

class GraspExecutor(Node):
    def __init__(self):
        super().__init__('grasp_executor_node')
        self.get_logger().info("Initializing Grasp Executor (ROS 2)...")
        
        self.robot = RobotController(self)
        self.robot.activate_gripper()
        
        # Load Config
        try:
            # In ROS 2, we should use parameters or share directory. 
            # For now, we assume config is in the package share or local.
            # We'll try to find it relative to this script or use a parameter.
            # For this refactor, we'll assume they are in the current working dir or config dir
            # But to be robust, let's look in the share directory if installed.
            try:
                pkg_share = get_package_share_directory('pose2grasp_core')
                config_path = os.path.join(pkg_share, 'config')
            except:
                # Fallback for local dev
                config_path = os.path.join(os.getcwd(), 'config')
                
            self.T_C_6 = np.load(os.path.join(config_path, 'T_C_6.npy'))
            self.T_TCP_6_scissor = np.load(os.path.join(config_path, 'T_TCP_6.npy'))
            self.T_TCP_6 = self.T_TCP_6_scissor.copy()
            self.T_TCP_6[0, 3] = 0.0
            self.T_TCP_6[1, 3] = 0.0
        except Exception as e:
            self.get_logger().fatal(f"Failed to load config: {e}")
            # We don't exit here to allow node to spin and show error, but logic is broken
            
    def run(self):
        self.get_logger().info("--- Starting Grasp Sequence ---")
        
        # 1. Load Data
        if not os.path.exists(POSE_FILENAME) or not os.path.exists(OBJECT_FILENAME):
            self.get_logger().error("Input files not found. Run detectors first.")
            return

        with open(POSE_FILENAME, 'r') as f:
            pose_type = f.read().strip()
        
        with open(OBJECT_FILENAME, 'r') as f:
            object_data = json.load(f)
            
        self.get_logger().info(f"Grasp: {pose_type}, Object: {object_data['dimensions']}")
        
        # 2. Calculate Poses
        poses = self._calculate_poses(object_data, pose_type)
        
        # 3. Execute
        self._execute_grasp(poses, pose_type)
        
        # 4. Finish
        self.robot.send_gripper_command("basic", 0)
        self.robot.send_joint_trajectory([self.robot.get_current_joint_values(), HOME_POSE_JOINTS])
        self.get_logger().info("Sequence Complete.")
        rclpy.shutdown()

    def _calculate_poses(self, object_data, pose_type):
        # Re-implementing logic from original main.py
        T_C_O = np.identity(4)
        T_C_O[:3, :3] = np.array(object_data['rotation_matrix'])
        T_C_O[:3, 3] = np.array(object_data['center'])
        
        T_B_6_scan = np.array(object_data['T_B_6_scan'])
        
        # T_Base_Object
        T_B_Object = T_B_6_scan @ self.T_C_6 @ T_C_O
        
        # Target TCP
        T_B_TCP = self._calculate_target_tcp(T_B_Object, object_data['dimensions'])
        
        # Scissor adjustment
        if pose_type.lower() == "scissor":
            self.T_TCP_6 = self.T_TCP_6_scissor.copy()
            # Rotate 90 deg Z
            R_z_90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
            T_rot = np.eye(4)
            T_rot[:3, :3] = R_z_90
            self.T_TCP_6 = self.T_TCP_6 @ T_rot
        else:
            self.T_TCP_6[0, 3] = 0.0
            self.T_TCP_6[1, 3] = 0.0

        # T_Base_Flange = T_Base_TCP * inv(T_TCP_Flange)
        T_B_6 = T_B_TCP @ np.linalg.inv(self.T_TCP_6)
        
        return {"grasp": T_B_6}

    def _calculate_target_tcp(self, T_B_O, dims):
        R_B_O = T_B_O[:3, :3]
        center_B = T_B_O[:3, 3]
        h = float(dims[2])
        
        FINGER_LEN = 0.015
        MARGIN = 0.05
        
        offset = max(0.0, (h * 0.5 - FINGER_LEN)) if h > MARGIN else 0.0
        target_pos = center_B + R_B_O[:, 2] * offset
        
        # Align axes
        gripper_z = -R_B_O[:, 2] # Approach vector
        gripper_y = R_B_O[:, 0]  # Align fingers with short side
        gripper_x = np.cross(gripper_y, gripper_z)
        
        # Normalize
        gripper_x /= np.linalg.norm(gripper_x)
        gripper_y /= np.linalg.norm(gripper_y)
        gripper_z /= np.linalg.norm(gripper_z)
        
        T_B_TCP = np.eye(4)
        T_B_TCP[:3, :3] = np.stack([gripper_x, gripper_y, gripper_z], axis=1)
        T_B_TCP[:3, 3] = target_pos
        return T_B_TCP

    def _execute_grasp(self, poses, pose_type):
        self.get_logger().info("Executing Grasp...")
        self.robot.send_gripper_command(pose_type, 0)
        
        # Move to Grasp Pose
        # Note: In a real system we need IK. 
        # Since RobotController.get_closest_ik_solution is mocked, this will just log.
        target_joints = self.robot.get_closest_ik_solution(poses["grasp"])
        if target_joints:
            self.robot.send_joint_trajectory([self.robot.get_current_joint_values(), target_joints])
            
            # Close Gripper
            self.robot.send_gripper_command(pose_type, 255)
            
            # Lift
            T_lift = poses["grasp"].copy()
            T_lift[2, 3] += 0.15
            lift_joints = self.robot.get_closest_ik_solution(T_lift)
            if lift_joints:
                self.robot.send_joint_trajectory([target_joints, lift_joints])

def main(args=None):
    rclpy.init(args=args)
    node = GraspExecutor()
    # Run the logic once then exit
    node.run()
    # We don't spin here because run() handles the sequence and shutdown
    
if __name__ == '__main__':
    main()
