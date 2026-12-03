#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import cv2
import numpy as np
import time
import math
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CompressedImage
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool


class ThermalOverlayNode(Node):
    def __init__(self):
        super().__init__('thermal_overlay_node')

        self.declare_parameter('rgb_fov_h', 37.5)
        self.declare_parameter('thermal_fov_h', 35.0)
        self.declare_parameter('camera_offset_x', 0.0)
        self.declare_parameter('camera_offset_y', 0.025)
        self.declare_parameter('object_distance', 2.0)
        self.declare_parameter('alpha_blend', 0.5)
        self.declare_parameter('alarm_threshold', 60.0)

        self.bridge = CvBridge()
        self.latest_rgb_bytes = None
        self.last_alarm_time = 0.0
        self.inspection_active = False

        qos_video = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        qos_state = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.sub_thermal = self.create_subscription(Image, '/sensors/thermal_image', self.thermal_callback, 1)
        self.sub_rgb = self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.rgb_callback, qos_video)
        self.sub_active = self.create_subscription(Bool, '/inspection/active', self.active_callback, qos_state)

        self.pub_overlay = self.create_publisher(Image, '/camera/thermal_overlay', 10)
        self.pub_hotspot = self.create_publisher(PointStamped, '/inspection/hotspot_localization', 10)

    def active_callback(self, msg):
        self.inspection_active = bool(msg.data)

    def rgb_callback(self, msg):
        self.latest_rgb_bytes = bytes(msg.data)

    def thermal_callback(self, msg):
        if self.latest_rgb_bytes is None:
            return

        try:
            therm_array = np.frombuffer(msg.data, dtype=np.float32).reshape((24, 32)).copy()
        except Exception as e:
            self.get_logger().error(f"Błąd dekodowania tablicy MLX: {e}")
            return

        np_arr = np.frombuffer(self.latest_rgb_bytes, np.uint8)
        rgb_frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if rgb_frame is None:
            return

        rgb_h, rgb_w, _ = rgb_frame.shape

        therm_array = np.rot90(therm_array, k=-1)
        therm_array = np.fliplr(therm_array)

        valid_mask = np.isfinite(therm_array) & (therm_array >= -40.0) & (therm_array <= 300.0)
        if not np.any(valid_mask):
            return
        if not np.all(valid_mask):
            therm_array[~valid_mask] = float(np.median(therm_array[valid_mask]))

        therm_array = cv2.medianBlur(therm_array.astype(np.float32), 3)

        dist = self.get_parameter('object_distance').value
        if dist <= 0.01:
            dist = 0.01

        fov_rgb = math.radians(self.get_parameter('rgb_fov_h').value)
        fov_therm = math.radians(self.get_parameter('thermal_fov_h').value)

        cam_offset_x = self.get_parameter('camera_offset_x').value
        cam_offset_y = self.get_parameter('camera_offset_y').value

        scene_w_rgb = 2.0 * dist * math.tan(fov_rgb / 2.0)
        scene_w_therm = 2.0 * dist * math.tan(fov_therm / 2.0)

        px_per_meter = rgb_w / scene_w_rgb

        t_w = int(scene_w_therm * px_per_meter)
        t_h = int(t_w * (therm_array.shape[0] / therm_array.shape[1]))

        off_x = int(cam_offset_x * px_per_meter)
        off_y = int(cam_offset_y * px_per_meter)

        if t_w < 10 or t_h < 10:
            return

        min_temp = 15.0
        max_temp = max(np.max(therm_array), 40.0)
        norm_therm = np.clip((therm_array - min_temp) / (max_temp - min_temp), 0, 1)
        heatmap_8bit = np.uint8(norm_therm * 255)
        colored_heatmap = cv2.applyColorMap(heatmap_8bit, cv2.COLORMAP_JET)

        colored_heatmap_resized = cv2.resize(colored_heatmap, (t_w, t_h), interpolation=cv2.INTER_CUBIC)

        alpha = self.get_parameter('alpha_blend').value

        center_x = (rgb_w // 2) + off_x
        center_y = (rgb_h // 2) + off_y

        start_x = center_x - (t_w // 2)
        start_y = center_y - (t_h // 2)

        x1, y1 = max(0, start_x), max(0, start_y)
        x2, y2 = min(rgb_w, start_x + t_w), min(rgb_h, start_y + t_h)

        map_x1, map_y1 = max(0, -start_x), max(0, -start_y)
        map_x2 = map_x1 + (x2 - x1)
        map_y2 = map_y1 + (y2 - y1)

        if x1 < x2 and y1 < y2:
            roi = rgb_frame[y1:y2, x1:x2]
            heat_crop = colored_heatmap_resized[map_y1:map_y2, map_x1:map_x2]
            blended = cv2.addWeighted(roi, 1.0 - alpha, heat_crop, alpha, 0)
            rgb_frame[y1:y2, x1:x2] = blended

        if self.pub_overlay.get_subscription_count() > 0:
            out_msg = self.bridge.cv2_to_imgmsg(rgb_frame, encoding="bgr8")
            self.pub_overlay.publish(out_msg)

        if not self.inspection_active:
            return

        alarm_thresh = self.get_parameter('alarm_threshold').value
        hot_pixels = therm_array[therm_array > alarm_thresh]

        if hot_pixels.size >= 3:
            current_max = float(np.max(hot_pixels))
            current_time = time.time()
            if current_time - self.last_alarm_time > 5.0:
                self.last_alarm_time = current_time
                self.report_anomaly(rgb_frame, current_max)

    def report_anomaly(self, frame, temp_val):
        file_path = "/home/radxa/Projects/robot_ws/latest_anomaly.jpg"

        cv2.putText(frame, f"ZAGROZENIE: {temp_val:.1f} C", (20, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.imwrite(file_path, frame)
        self.get_logger().warn(f"Zapisano zdjecie z anomalia {temp_val:.1f} C")

        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub_hotspot.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ThermalOverlayNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()