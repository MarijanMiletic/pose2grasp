#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import cv2
import joblib
from collections import deque, Counter
import os
import sys
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
import message_filters
from ament_index_python.packages import get_package_share_directory

from pose2grasp_core.utils import RobotController

# Constants
HOME_POSE_JOINTS = np.deg2rad([-89, -6, -140, -54, 91, 45]).tolist()
VOTING_WINDOW_SIZE = 15
VOTING_AGREEMENT_PERCENTAGE = 0.7
OUTPUT_FILENAME = "pose_result.txt"

# OpenPose / Model Constants (Mocked or Configured)
# In a real migration, we'd need to ensure OpenPose is available or dockerized.
# For now, we assume the paths are set via environment or config.

class HandPoseClassifierLogic:
    def __init__(self, model_path, encoder_path, logger):
        self.logger = logger
        try:
            self.classifier_model = joblib.load(model_path)
            self.label_encoder = joblib.load(encoder_path)
            self.logger.info(f"Loaded models from {model_path}")
        except Exception as e:
            self.logger.error(f"Failed to load models: {e}")
            self.classifier_model = None
            
        self.fx = self.fy = self.cx = self.cy = None
        # self.hand_estimator = Hand(hand_model_path) # TODO: Re-enable OpenPose

    def set_camera_intrinsics(self, fx, fy, cx, cy):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy

    def process_frame(self, rgb_image, depth_image):
        if self.classifier_model is None:
            return None
        # TODO: Re-implement OpenPose logic here
        # For the purpose of this refactor, we are focusing on structure.
        # The original logic requires the 'src.hand' module from OpenPose.
        return "basic" # Mock return for testing flow

class PoseDetectorNode(Node):
    def __init__(self):
        super().__init__('pose_detector_node')
        self.get_logger().info("Initializing Pose Detector Node (ROS 2)...")

        self.declare_parameter('model_type', 'xgboost')
        model_type = self.get_parameter('model_type').value
        
        # Paths
        # Assuming models are installed to share directory or provided via path
        # For now, we'll look in the source directory or a configured path
        # In a real deployment, use ament_index to find models
        self.src_dir = os.getcwd() # Placeholder
        
        # Initialize Logic
        # self.logic = HandPoseClassifierLogic(..., self.get_logger())
        
        self.bridge = CvBridge()
        self.vote_buffer = deque(maxlen=VOTING_WINDOW_SIZE)
        self.min_votes = int(VOTING_WINDOW_SIZE * VOTING_AGREEMENT_PERCENTAGE)
        self.task_complete = False
        
        # Robot Controller
        self.robot = RobotController(self)
        
        # Move to Home
        self.move_to_home()

        # Subscribers
        self.rgb_sub = message_filters.Subscriber(self, Image, "/camera/color/image_raw")
        self.depth_sub = message_filters.Subscriber(self, Image, "/camera/aligned_depth_to_color/image_raw")
        
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], 10, 0.2
        )
        self.ts.registerCallback(self.synchronized_callback)
        
        self.get_logger().info("Waiting for camera info...")
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.camera_info_cb, 10)
        self.camera_intrinsics_set = False

    def move_to_home(self):
        self.get_logger().info("Moving robot to HOME_POSE...")
        current = self.robot.get_current_joint_values()
        if current:
            self.robot.send_joint_trajectory([current, HOME_POSE_JOINTS])
        else:
            self.get_logger().warn("Could not get current joints, sending HOME directly")
            self.robot.send_joint_trajectory([HOME_POSE_JOINTS])

    def camera_info_cb(self, msg):
        if not self.camera_intrinsics_set:
            # self.logic.set_camera_intrinsics(msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            self.camera_intrinsics_set = True
            self.get_logger().info("Camera intrinsics set.")

    def synchronized_callback(self, rgb_msg, depth_msg):
        if self.task_complete:
            return

        try:
            rgb_image = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, "16UC1")
        except Exception as e:
            self.get_logger().error(f"Bridge error: {e}")
            return

        # label = self.logic.process_frame(rgb_image, depth_image)
        label = "basic" # Mock
        
        if label:
            self.vote_buffer.append(label)
            self.get_logger().info(f"Voting: {label} ({len(self.vote_buffer)}/{VOTING_WINDOW_SIZE})")
            
            if len(self.vote_buffer) >= VOTING_WINDOW_SIZE:
                counts = Counter(self.vote_buffer)
                most_common, count = counts.most_common(1)[0]
                if count >= self.min_votes:
                    self.write_result_and_shutdown(most_common)

    def write_result_and_shutdown(self, label):
        self.task_complete = True
        self.get_logger().info(f"--- STABLE POSE DETECTED: '{label}' ---")
        try:
            with open(OUTPUT_FILENAME, 'w') as f:
                f.write(label)
        except IOError as e:
            self.get_logger().error(f"Failed to write result: {e}")
        
        self.get_logger().info("Shutting down node.")
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = PoseDetectorNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except Exception as e:
        print(f"Exception: {e}")
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
