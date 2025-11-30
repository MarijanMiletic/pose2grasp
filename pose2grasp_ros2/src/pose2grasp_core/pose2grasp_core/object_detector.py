#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import cv2
import open3d as o3d
import json
import os
import sys
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
import message_filters
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

from pose2grasp_core.utils import RobotController

# Constants
OUTPUT_FILENAME = "object_data.json"
SCAN_POSE_JOINTS = np.deg2rad([-89.35, -102.64, -22.66, -143.08, 92.83, 45.45]).tolist()

# Parameters
VOXEL_SIZE = 0.005
PLANE_DIST_THRESHOLD = 0.015
DBSCAN_EPS = 0.025
DBSCAN_MIN_POINTS = 50
DEPTH_RANGE_MIN = 0.4
DEPTH_RANGE_MAX = 2.0

class ObjectDetectorLogic:
    def __init__(self, camera_intrinsics, logger):
        self.logger = logger
        self.fx = camera_intrinsics.k[0]
        self.fy = camera_intrinsics.k[4]
        self.cx = camera_intrinsics.k[2]
        self.cy = camera_intrinsics.k[5]
        self.logger.info("ObjectDetectorLogic initialized.")

    def create_pcd_from_rgbd(self, rgb_image, depth_image):
        """Creates an Open3D PointCloud from RGB and Depth images."""
        depth_16u = np.asarray(depth_image)
        rgb_bgr = np.asarray(rgb_image)
        
        valid_mask = (depth_16u > (DEPTH_RANGE_MIN * 1000)) & (depth_16u < (DEPTH_RANGE_MAX * 1000))
        indices = np.array(np.nonzero(valid_mask)).T
        if indices.shape[0] == 0:
            self.logger.warn("No valid depth points found.")
            return None
        
        us = indices[:, 1].astype(np.float32)
        vs = indices[:, 0].astype(np.float32)
        zs = depth_16u[indices[:, 0], indices[:, 1]].astype(np.float32) / 1000.0
        
        xs = (us - self.cx) * zs / self.fx
        ys = (vs - self.cy) * zs / self.fy
        
        points = np.stack((xs, ys, zs), axis=-1)
        colors_rgb = cv2.cvtColor(rgb_bgr, cv2.COLOR_BGR2RGB)[indices[:, 0], indices[:, 1]]
        
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.colors = o3d.utility.Vector3dVector(colors_rgb / 255.0)
        return pcd

    def find_largest_object_data(self, pcd):
        if not pcd or not pcd.has_points():
            return None

        pcd_down = pcd.voxel_down_sample(VOXEL_SIZE)
        
        # Plane segmentation
        try:
            plane_model, inliers = pcd_down.segment_plane(PLANE_DIST_THRESHOLD, 3, 1000)
            if len(inliers) > DBSCAN_MIN_POINTS:
                objects_cloud = pcd_down.select_by_index(inliers, invert=True)
                plane_cloud = pcd_down.select_by_index(inliers)
                plane_detected = True
            else:
                objects_cloud = pcd_down
                plane_detected = False
        except RuntimeError:
            objects_cloud = pcd_down
            plane_detected = False

        if not objects_cloud.has_points():
            return None

        # Clustering
        labels = np.array(objects_cloud.cluster_dbscan(DBSCAN_EPS, DBSCAN_MIN_POINTS, print_progress=False))
        if labels.max() < 0:
            return None
            
        valid_clusters = [objects_cloud.select_by_index(np.where(labels == i)[0]) for i in range(labels.max() + 1)]
        valid_clusters.sort(key=lambda x: len(x.points), reverse=True)
        largest_cluster = valid_clusters[0]

        # OBB Calculation
        if plane_detected:
            # Align with plane normal
            plane_normal = np.array(plane_model[:3])
            if np.dot(plane_normal, -plane_cloud.get_center()) < 0:
                plane_normal = -plane_normal
            z_axis = plane_normal / np.linalg.norm(plane_normal)
            
            ref_vec = np.array([1., 0., 0.])
            if np.abs(np.dot(z_axis, ref_vec)) > 0.95:
                ref_vec = np.array([0., 1., 0.])
            y_axis_temp = np.cross(z_axis, ref_vec)
            y_axis_temp /= np.linalg.norm(y_axis_temp)
            x_axis_temp = np.cross(y_axis_temp, z_axis)
            x_axis_temp /= np.linalg.norm(x_axis_temp)
            R_world_to_plane = np.stack([x_axis_temp, y_axis_temp, z_axis], axis=0)
            
            # Project to 2D plane
            transformed_points = (R_world_to_plane @ np.asarray(largest_cluster.points).T).T
            points_2d = transformed_points[:, :2].astype(np.float32)
            rect_2d = cv2.minAreaRect(points_2d)
            center_2d, (width, height), angle_deg = rect_2d
            
            # Align Y axis with longer side
            if width < height:
                angle_for_y = angle_deg
                dims_2d = [width, height]
            else:
                angle_for_y = angle_deg + 90
                dims_2d = [height, width]
                
            angle_rad = np.deg2rad(angle_for_y - 90.0)
            c, s = np.cos(angle_rad), np.sin(angle_rad)
            R_on_plane = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            
            final_rotation = R_world_to_plane.T @ R_on_plane
            
            # Height calculation
            plane_z = np.mean((R_world_to_plane @ np.asarray(plane_cloud.points).T).T[:, 2])
            max_z = np.max(transformed_points[:, 2])
            height_z = abs(max_z - plane_z)
            
            dimensions = np.array([dims_2d[0], dims_2d[1], height_z])
            
            # Center
            center_plane = np.array([center_2d[0], center_2d[1], plane_z + height_z/2])
            center = R_world_to_plane.T @ center_plane
            
        else:
            obb = largest_cluster.get_oriented_bounding_box()
            center = obb.get_center()
            final_rotation = obb.R
            dimensions = obb.extent

        return center, final_rotation, dimensions

class ObjectDetectorNode(Node):
    def __init__(self):
        super().__init__('object_detector_node')
        self.get_logger().info("Initializing Object Detector Node (ROS 2)...")
        
        self.bridge = CvBridge()
        self.robot = RobotController(self)
        self.logic = None
        self.task_complete = False
        
        # Move to Scan Pose
        self.move_to_scan()
        
        # Subscribers
        self.rgb_sub = message_filters.Subscriber(self, Image, "/camera/color/image_raw")
        self.depth_sub = message_filters.Subscriber(self, Image, "/camera/aligned_depth_to_color/image_raw")
        self.ts = message_filters.ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], 10, 0.2)
        self.ts.registerCallback(self.synchronized_callback)
        
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.camera_info_cb, 10)

    def move_to_scan(self):
        self.get_logger().info("Moving to SCAN_POSE...")
        current = self.robot.get_current_joint_values()
        if current:
            self.robot.send_joint_trajectory([current, SCAN_POSE_JOINTS])
        else:
            self.robot.send_joint_trajectory([SCAN_POSE_JOINTS])
        
        # Wait for move to complete (simple sleep for now, ideally check joint states)
        # In a real async node, we'd use a state machine or callback
        
    def camera_info_cb(self, msg):
        if self.logic is None:
            self.logic = ObjectDetectorLogic(msg, self.get_logger())
            self.get_logger().info("Camera intrinsics received.")

    def synchronized_callback(self, rgb_msg, depth_msg):
        if self.task_complete or self.logic is None:
            return

        try:
            rgb_image = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, "16UC1")
        except Exception as e:
            self.get_logger().error(f"Bridge error: {e}")
            return

        # Get robot pose at scan time
        T_B_6_scan = self.robot.get_current_tool_pose()
        
        result = self.logic.find_largest_object_data(self.logic.create_pcd_from_rgbd(rgb_image, depth_image))
        
        if result:
            center, rotation, dims = result
            self.write_result_and_shutdown(center, rotation, dims, T_B_6_scan)

    def write_result_and_shutdown(self, center, rotation, dims, T_B_6_scan):
        self.task_complete = True
        output_data = {
            "center": center.tolist(),
            "rotation_matrix": rotation.tolist(),
            "dimensions": dims.tolist(),
            "T_B_6_scan": T_B_6_scan.tolist()
        }
        
        try:
            with open(OUTPUT_FILENAME, 'w') as f:
                json.dump(output_data, f, indent=4)
            self.get_logger().info(f"Object data saved to {OUTPUT_FILENAME}")
        except IOError as e:
            self.get_logger().error(f"Failed to write file: {e}")
            
        self.get_logger().info("Shutting down.")
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetectorNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
