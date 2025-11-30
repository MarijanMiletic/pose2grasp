import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
import numpy as np
import time
from typing import List, Optional

class RobotController:
    """
    A ROS 2 controller for the UR5 robot and Robotiq gripper.
    Wraps FollowJointTrajectory action and gripper commands.
    """
    def __init__(self, node: Node):
        self.node = node
        self.joint_names = [
            "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
            "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
        ]
        
        # Action Client for robot arm
        self._arm_client = ActionClient(
            self.node, FollowJointTrajectory, '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )
        
        # Subscriber for joint states
        self._joint_sub = self.node.create_subscription(
            JointState, '/joint_states', self._joint_state_cb, 10
        )
        self._current_joints = None
        
        # Wait for action server
        # self.node.get_logger().info("Waiting for arm trajectory controller...")
        # self._arm_client.wait_for_server() # Non-blocking wait in init is better usually, but for simplicity:
        
    def _joint_state_cb(self, msg: JointState):
        # Map msg.position to self.joint_names order
        # This is a simplified mapping, assuming 6 joints match
        # In production, check names
        position_map = {name: pos for name, pos in zip(msg.name, msg.position)}
        try:
            self._current_joints = [position_map[name] for name in self.joint_names]
        except KeyError:
            pass # Joint names might not match exactly or be incomplete

    def get_current_joint_values(self) -> Optional[List[float]]:
        """Returns the current joint angles in radians."""
        # Spin once to ensure we get a message if we haven't
        # rclpy.spin_once(self.node, timeout_sec=0.1)
        return self._current_joints

    def send_joint_trajectory(self, joint_points: List[List[float]], duration: float = 5.0):
        """
        Sends a joint trajectory to the robot.
        :param joint_points: List of joint configurations (each is a list of 6 floats).
        :param duration: Time to reach the target.
        """
        if not self._arm_client.wait_for_server(timeout_sec=1.0):
            self.node.get_logger().error("Arm action server not available")
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names
        
        for i, point in enumerate(joint_points):
            traj_point = JointTrajectoryPoint()
            traj_point.positions = point
            traj_point.time_from_start.sec = int(duration * (i+1)) # Simple timing
            goal_msg.trajectory.points.append(traj_point)
            
        self.node.get_logger().info(f"Sending trajectory with {len(joint_points)} points")
        send_goal_future = self._arm_client.send_goal_async(goal_msg)
        # We don't wait for result here to avoid blocking the node loop, 
        # but in a script we might want to.
        
    def activate_gripper(self):
        """Activates the Robotiq gripper."""
        # TODO: Implement gripper activation via ROS 2 topics/actions
        self.node.get_logger().info("Mock: Gripper activated")

    def send_gripper_command(self, mode: str, position: int):
        """
        Sends a command to the gripper.
        :param mode: 'basic', 'pinch', 'wide', 'scissor'
        :param position: 0 (open) to 255 (closed)
        """
        # TODO: Implement gripper control
        self.node.get_logger().info(f"Mock: Gripper command {mode} -> {position}")

    def get_current_tool_pose(self):
        """Returns the current TCP pose as a 4x4 matrix."""
        # TODO: Use tf2 to lookup transform base -> tool0
        return np.eye(4)

    def get_closest_ik_solution(self, pose_matrix):
        """Calculates IK for the given pose."""
        # TODO: Use MoveIt 2 service for IK
        self.node.get_logger().warn("Mock: IK not implemented, returning current joints")
        return self.get_current_joint_values()
