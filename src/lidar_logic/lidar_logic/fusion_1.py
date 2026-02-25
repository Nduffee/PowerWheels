# main_fusion.py
import rclpy
from lidar_node import LidarLogic
from camera import get_camera_objects, release_camera
import cv2
import time

def main(args=None):
    rclpy.init(args=args)
    lidar_node = LidarLogic()

    try:
        while rclpy.ok():
            # Spin once to get latest LiDAR data
            rclpy.spin_once(lidar_node, timeout_sec=0.1)

            # Get camera data
            objects, frame = get_camera_objects()

            # Fusion logic: print both
            if objects:
                lidar_node.get_logger().info(f"Camera detected: {objects}")
            if lidar_node.front_distance is not None:
                lidar_node.get_logger().info(f"LiDAR front distance: {lidar_node.front_distance:.2f} m")

            # Show camera feed
            if frame is not None:
                cv2.imshow("Camera Feed", frame)
                cv2.waitKey(1)

            time.sleep(0.05)  # optional small delay

    except KeyboardInterrupt:
        pass
    finally:
        release_camera()
        lidar_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
