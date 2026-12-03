#!/usr/bin/env python3
import ctypes
import os
import subprocess
import threading
import time
from pathlib import Path
import yaml

_DEFAULT_QNN_DIR = str(Path.home() / "yolo_q6a")
os.environ["HEXAGON_UNSIGNED_PD"] = "1"
os.environ["CDSP_UNSIGNED_PD_ENABLE"] = "1"
os.environ["ADSP_LIBRARY_PATH"] = (
    f"{_DEFAULT_QNN_DIR}:/usr/lib/dsp/cdsp:/usr/lib/dsp/adsp:/usr/lib/rfsa/adsp"
)
os.environ["CDSP_LIBRARY_PATH"] = os.environ["ADSP_LIBRARY_PATH"]

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Int32, Bool


def extract_configuration():
    config_file = os.path.join(
        get_package_share_directory("my_robot_system"),
        "config",
        "general_configuration.yaml",
    )
    with open(config_file, "r") as f:
        return yaml.safe_load(f)


def load_extrinsic_matrix(yaml_path):
    with open(yaml_path, "r") as f:
        data_yaml = yaml.safe_load(f)
    return np.array(data_yaml["extrinsic_matrix"], dtype=np.float64)


def load_intrinsic_matrix(yaml_path):
    with open(yaml_path, "r") as f:
        data_yaml = yaml.safe_load(f)
    camera_matrix = np.array(
        data_yaml["camera_matrix"]["data"], dtype=np.float64
    ).reshape((3, 3))
    distortion_coefficients = np.array(
        data_yaml["distortion_coefficients"]["data"], dtype=np.float64
    ).reshape((1, -1))
    return camera_matrix, distortion_coefficients


def laserscan_to_xyz_array(scan_msg, skip_rate=1):
    ranges = np.array(scan_msg.ranges, dtype=np.float64)
    angles = np.linspace(
        scan_msg.angle_min, scan_msg.angle_max, len(ranges), endpoint=False
    )
    valid_mask = (
        np.isfinite(ranges)
        & (ranges > scan_msg.range_min)
        & (ranges < scan_msg.range_max)
    )
    ranges = ranges[valid_mask]
    angles = angles[valid_mask]

    if skip_rate > 1:
        ranges = ranges[::skip_rate]
        angles = angles[::skip_rate]

    if len(ranges) == 0:
        return np.zeros((0, 3), dtype=np.float64)

    x = ranges * np.cos(angles)
    y = ranges * np.sin(angles)
    z = np.zeros_like(x)
    return np.column_stack((x, y, z))


class RecognitionNode(Node):
    def __init__(self):
        super().__init__("recognition_node")

        default_system_lib = (
            "/home/radxa/qairt/2.42.0.251225/lib/aarch64-ubuntu-gcc9.4/libQnnSystem.so"
        )
        default_pipeline = (
            "libcamerasrc exposure-value=2.5 brightness=0.25 gamma=2.6 ! "
            "videorate drop-only=true max-rate=15 ! "
            "video/x-raw,format=RGBA,width=1280,height=720,framerate=15/1 ! "
            "videoconvert ! "
            "video/x-raw,format=BGR ! "
            "videoflip method=rotate-180 ! "
            "appsink drop=true max-buffers=1 sync=false"
        )
        self.declare_parameter("qnn_dir", _DEFAULT_QNN_DIR)
        self.declare_parameter("model_file", "yolov8_q6a.bin")
        self.declare_parameter("backend_file", "libQnnHtp.so")
        self.declare_parameter("system_lib_path", default_system_lib)
        self.declare_parameter("runner_lib_file", "libyolo_qnn.so")
        self.declare_parameter("camera_pipeline", default_pipeline)
        self.declare_parameter("inference_hz", 10.0)
        self.declare_parameter("confidence_threshold", 0.65)
        self.declare_parameter("iou_threshold", 0.45)
        self.declare_parameter("jpeg_quality", 85)
        self.declare_parameter("person_cooldown_sec", 10.0)
        self.declare_parameter("lidar_skip_rate", 1)
        self.declare_parameter("draw_lidar_points", True)

        self.declare_parameter("raw_topic", "/camera/image_raw/compressed")
        self.declare_parameter("raw_jpeg_quality", 50)
        self.declare_parameter("raw_crop_416", True)
        self.declare_parameter("flip_180", False)

        self.qnn_dir = Path(self.get_parameter("qnn_dir").value).expanduser().resolve()
        self.model_path = (self.qnn_dir / self.get_parameter("model_file").value).resolve()
        self.backend_path = (self.qnn_dir / self.get_parameter("backend_file").value).resolve()
        self.system_lib_path = Path(self.get_parameter("system_lib_path").value).expanduser().resolve()
        self.runner_lib_path = (self.qnn_dir / self.get_parameter("runner_lib_file").value).resolve()
        self.inference_hz = max(0.1, float(self.get_parameter("inference_hz").value))
        self.conf_threshold = float(self.get_parameter("confidence_threshold").value)
        self.iou_threshold = float(self.get_parameter("iou_threshold").value)
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        self.person_cooldown_sec = float(self.get_parameter("person_cooldown_sec").value)
        self.lidar_skip_rate = int(self.get_parameter("lidar_skip_rate").value)
        self.draw_lidar_points = bool(self.get_parameter("draw_lidar_points").value)
        self.raw_topic = str(self.get_parameter("raw_topic").value)
        self.raw_jpeg_quality = int(self.get_parameter("raw_jpeg_quality").value)
        self.raw_crop_416 = bool(self.get_parameter("raw_crop_416").value)
        self.flip_180 = bool(self.get_parameter("flip_180").value)
        camera_pipeline = str(self.get_parameter("camera_pipeline").value)

        self.inspection_active = False
        self.last_person_alarm_time = 0.0
        self.prev_infer_time = time.monotonic()

        self.T_extrinsic = None
        self.T_intrinsic = None
        self.distortion_coefficients = None
        lidar_topic = "/scan"

        try:
            cfg = extract_configuration()
            cfg_folder = cfg["general"]["config_folder"]
            extrinsic_yaml = os.path.join(
                cfg_folder, cfg["general"]["camera_extrinsic_calibration"]
            )
            intrinsic_yaml = os.path.join(
                cfg_folder, cfg["general"]["camera_intrinsic_calibration"]
            )
            self.T_extrinsic = load_extrinsic_matrix(extrinsic_yaml)
            self.T_intrinsic, self.distortion_coefficients = load_intrinsic_matrix(
                intrinsic_yaml
            )
            lidar_topic = cfg["lidar"]["lidar_topic"]
            self.get_logger().info(
                f"Załadowano kalibrację LiDAR-kamera (topik: {lidar_topic})"
            )
        except Exception as exc:
            self.get_logger().warning(
                f"Nie udało się wczytać kalibracji LiDAR-kamera: {exc}"
            )

        for required_path in (
            self.runner_lib_path,
            self.model_path,
            self.backend_path,
            self.system_lib_path,
        ):
            if not required_path.is_file():
                raise FileNotFoundError(f"Brak wymaganego pliku: {required_path}")

        qos_state = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_lidar = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._scan_lock = threading.Lock()
        self._latest_scan = None

        self.sub_lidar = self.create_subscription(
            LaserScan, lidar_topic, self._lidar_callback, qos_lidar
        )
        self.sub_active = self.create_subscription(
            Bool, "/inspection/active", self._active_callback, qos_state
        )
        self.raw_image_pub = self.create_publisher(
            CompressedImage, self.raw_topic, 10
        )
        self.image_pub = self.create_publisher(
            CompressedImage, "/person_detections/compressed", 10
        )
        self.count_pub = self.create_publisher(
            Int32, "/person_detections/count", 10
        )
        self.person_loc_pub = self.create_publisher(
            PointStamped, "/inspection/person_localization", 10
        )

        os.chdir(self.qnn_dir)

        self._qnn_lock = threading.Lock()
        self._qnn_lib = None
        self._boxes_buf = np.zeros((4, 8400), dtype=np.float32)
        self._scores_buf = np.zeros((80, 8400), dtype=np.float32)
        self._init_persistent_qnn()

        self.cap = cv2.VideoCapture(camera_pipeline, cv2.CAP_GSTREAMER)
        if not self.cap.isOpened():
            self._cleanup_qnn()
            raise RuntimeError(
                "Nie można otworzyć kamery CSI. Sprawdź pipeline GStreamer i czy "
                "żaden inny proces nie używa kamery."
            )

        self._stop_event = threading.Event()
        self._new_frame_event = threading.Event()
        self._frame_lock = threading.Lock()
        self._latest_frame = None
        self._latest_frame_stamp = None
        self._frame_sequence = 0

        self._capture_thread = threading.Thread(
            target=self._capture_loop, name="csi-capture", daemon=True
        )
        self._inference_thread = threading.Thread(
            target=self._inference_loop, name="qnn-inference", daemon=True
        )
        self._capture_thread.start()
        self._inference_thread.start()
        self.get_logger().info(
            f"Uruchomiono. Publikuję: {self.raw_topic}, "
            "/person_detections/compressed, /person_detections/count oraz /inspection/person_localization"
        )

    def _lidar_callback(self, msg):
        with self._scan_lock:
            self._latest_scan = msg

    def _active_callback(self, msg):
        self.inspection_active = bool(msg.data)

    def _init_persistent_qnn(self):
        lib = ctypes.CDLL(str(self.runner_lib_path))
        lib.yolo_qnn_init.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p]
        lib.yolo_qnn_init.restype = ctypes.c_int
        lib.yolo_qnn_infer.argtypes = [
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        lib.yolo_qnn_infer.restype = ctypes.c_int
        lib.yolo_qnn_cleanup.restype = None

        rc = lib.yolo_qnn_init(
            str(self.backend_path).encode("utf-8"),
            str(self.system_lib_path).encode("utf-8"),
            str(self.model_path).encode("utf-8"),
        )
        if rc != 0:
            self.get_logger().warning(
                f"Pierwsza próba inicjalizacji HTP zwróciła {rc}, rozgrzewam CDSP przez fastrpc_test..."
            )
            lib.yolo_qnn_cleanup()
            subprocess.run(
                ["fastrpc_test", "-a", "v68"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=10.0,
                check=False,
            )
            time.sleep(1.5)
            rc = lib.yolo_qnn_init(
                str(self.backend_path).encode("utf-8"),
                str(self.system_lib_path).encode("utf-8"),
                str(self.model_path).encode("utf-8"),
            )
            if rc != 0:
                raise RuntimeError(
                    f"Inicjalizacja trwałego kontekstu QNN HTP nie powiodła się (kod {rc})"
                )
        self._qnn_lib = lib

    def _cleanup_qnn(self):
        with self._qnn_lock:
            if self._qnn_lib is not None:
                try:
                    self._qnn_lib.yolo_qnn_cleanup()
                finally:
                    self._qnn_lib = None

    def _publish_raw_camera_frame(self, frame):
        if self.raw_crop_416 and frame.shape[1] >= 1000 and frame.shape[0] >= 720:
            cropped = frame[0:720, 280:1000]
            out_frame = cv2.resize(cropped, (416, 416), interpolation=cv2.INTER_LINEAR)
        else:
            out_frame = frame

        ok, enc = cv2.imencode(
            ".jpg", out_frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.raw_jpeg_quality]
        )
        if not ok:
            return

        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        msg.format = "jpeg"
        msg.data = enc.tobytes()
        self.raw_image_pub.publish(msg)

    def _capture_loop(self):
        failed_reads = 0
        while not self._stop_event.is_set():
            ok, frame = self.cap.read()
            if not ok or frame is None:
                failed_reads += 1
                if failed_reads == 1 or failed_reads % 50 == 0:
                    self.get_logger().warning(
                        f"Nie udało się pobrać klatki z CSI (próba {failed_reads})"
                    )
                self._stop_event.wait(0.05)
                continue

            failed_reads = 0
            stamp = self.get_clock().now().to_msg()
            if self.flip_180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)

            with self._frame_lock:
                self._latest_frame = frame
                self._latest_frame_stamp = stamp
                self._frame_sequence += 1
            self._new_frame_event.set()

            try:
                self._publish_raw_camera_frame(frame)
            except Exception as exc:
                self.get_logger().warning(f"Błąd publikacji raw frame: {exc}")

    def _project_lidar_points(self, scan_msg):
        if (
            scan_msg is None
            or self.T_extrinsic is None
            or self.T_intrinsic is None
            or self.distortion_coefficients is None
        ):
            return None, None

        xyz_lidar = laserscan_to_xyz_array(scan_msg, skip_rate=self.lidar_skip_rate)
        if xyz_lidar.shape[0] == 0:
            return None, None

        ones = np.ones((xyz_lidar.shape[0], 1), dtype=np.float64)
        xyz_lidar_x4 = np.hstack((xyz_lidar, ones))
        xyz_cam = (xyz_lidar_x4 @ self.T_extrinsic.T)[:, :3]

        front_mask = xyz_cam[:, 2] > 0.0
        xyz_cam_front = xyz_cam[front_mask]
        xyz_lidar_front = xyz_lidar[front_mask]

        if xyz_cam_front.shape[0] == 0:
            return None, None

        rvec = np.zeros((3, 1), dtype=np.float64)
        tvec = np.zeros((3, 1), dtype=np.float64)
        img_pts, _ = cv2.projectPoints(
            xyz_cam_front, rvec, tvec, self.T_intrinsic, self.distortion_coefficients
        )
        pts = img_pts.reshape(-1, 2)
        scale = 720.0 / 416.0
        pts[:, 0] = pts[:, 0] * scale + 280.0
        pts[:, 1] = pts[:, 1] * scale
        return pts, xyz_lidar_front

    def _report_person_detection(self, annotated_frame, person_count, person_local_xy, frame_stamp=None):
        if not self.inspection_active or person_count <= 0:
            return
        now = time.time()
        if now - self.last_person_alarm_time < self.person_cooldown_sec:
            return
        self.last_person_alarm_time = now
        msg = PointStamped()
        msg.header.stamp = frame_stamp if frame_stamp is not None else self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        if person_local_xy is not None:
            msg.point.x = float(person_local_xy[0])
            msg.point.y = float(person_local_xy[1])
            msg.point.z = 0.0
        self.person_loc_pub.publish(msg)
        cv2.imwrite("/home/radxa/Projects/robot_ws/latest_person.jpg", annotated_frame)

    def _inference_loop(self):
        last_sequence = 0
        last_inference_start = 0.0
        min_period = 1.0 / self.inference_hz

        while not self._stop_event.is_set():
            self._new_frame_event.wait(timeout=0.5)
            if self._stop_event.is_set():
                break
            self._new_frame_event.clear()

            elapsed = time.monotonic() - last_inference_start
            remaining = min_period - elapsed if last_inference_start else 0.0
            if remaining > 0 and self._stop_event.wait(remaining):
                break

            with self._frame_lock:
                if self._latest_frame is None or self._frame_sequence == last_sequence:
                    continue
                frame = self._latest_frame.copy()
                frame_stamp = self._latest_frame_stamp
                sequence = self._frame_sequence

            with self._scan_lock:
                scan_msg = self._latest_scan

            last_sequence = sequence
            last_inference_start = time.monotonic()
            try:
                t0 = time.monotonic()
                annotated, person_count, person_local_xy = self._infer_and_annotate(
                    frame, scan_msg
                )
                infer_ms = (time.monotonic() - t0) * 1000.0
                self._publish_result(annotated, person_count)
                self._report_person_detection(
                    annotated, person_count, person_local_xy, frame_stamp
                )
                self.get_logger().info(
                    f"Klatka {sequence}: wykryte osoby po NMS = {person_count} ({infer_ms:.1f} ms)"
                )
            except Exception as exc:
                self.get_logger().error(f"Błąd inferencji QNN: {exc}")

    def _run_qnn(self, frame):
        image_h, image_w = frame.shape[:2]
        crop_size = min(image_h, image_w)
        crop_x = (image_w - crop_size) // 2
        crop_y = (image_h - crop_size) // 2
        cropped = frame[crop_y:crop_y + crop_size, crop_x:crop_x + crop_size]

        rgb = cv2.cvtColor(cropped, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (640, 640), interpolation=cv2.INTER_LINEAR)
        tensor = resized.astype(np.float32) / 255.0
        tensor = np.transpose(tensor, (2, 0, 1))[np.newaxis, ...]
        tensor = np.ascontiguousarray(tensor, dtype=np.float32)

        with self._qnn_lock:
            if self._qnn_lib is None:
                raise RuntimeError("Kontekst QNN został już zamknięty")
            rc = self._qnn_lib.yolo_qnn_infer(
                tensor.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                self._boxes_buf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                self._scores_buf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            )
            if rc != 0:
                raise RuntimeError(f"yolo_qnn_infer zwrócił kod błędu {rc}")
            return self._boxes_buf.T.copy(), self._scores_buf.copy(), crop_size, crop_x, crop_y

    def _infer_and_annotate(self, frame, scan_msg):
        boxes, scores, crop_size, crop_x, crop_y = self._run_qnn(frame)
        best_classes = np.argmax(scores, axis=0)
        person_scores = scores[0]
        candidate_ids = np.flatnonzero(
            (best_classes == 0) & (person_scores >= self.conf_threshold)
        )
        image_h, image_w = frame.shape[:2]
        scale = crop_size / 640.0
        nms_boxes = []
        nms_scores = []

        for anchor_id in candidate_ids:
            cx, cy, box_w, box_h = boxes[anchor_id]
            if not np.all(np.isfinite([cx, cy, box_w, box_h])):
                continue
            if box_w <= 0 or box_h <= 0:
                continue

            x1 = (cx - box_w / 2.0) * scale + crop_x
            y1 = (cy - box_h / 2.0) * scale + crop_y
            x2 = (cx + box_w / 2.0) * scale + crop_x
            y2 = (cy + box_h / 2.0) * scale + crop_y

            left = max(0, min(image_w - 1, int(np.floor(x1))))
            top = max(0, min(image_h - 1, int(np.floor(y1))))
            right = max(0, min(image_w, int(np.ceil(x2))))
            bottom = max(0, min(image_h, int(np.ceil(y2))))
            box_pixel_w = right - left
            box_pixel_h = bottom - top
            if box_pixel_w < 2 or box_pixel_h < 2:
                continue

            nms_boxes.append([left, top, box_pixel_w, box_pixel_h])
            nms_scores.append(float(person_scores[anchor_id]))

        if nms_boxes:
            kept = cv2.dnn.NMSBoxes(
                nms_boxes,
                nms_scores,
                self.conf_threshold,
                self.iou_threshold,
            )
            kept = np.asarray(kept).reshape(-1) if len(kept) else np.asarray([])
        else:
            kept = np.asarray([])

        projected_points, lidar_xyz = self._project_lidar_points(scan_msg)
        annotated = frame.copy()

        if self.draw_lidar_points and projected_points is not None:
            for pt in projected_points:
                u, v = int(pt[0]), int(pt[1])
                if 0 <= u < image_w and 0 <= v < image_h:
                    cv2.circle(annotated, (u, v), 2, (0, 255, 255), -1)

        closest_person_xy = None
        closest_person_dist = float("inf")

        for kept_index in kept:
            index = int(kept_index)
            x, y, box_w, box_h = nms_boxes[index]
            confidence = nms_scores[index]

            distance_str = ""
            if projected_points is not None and lidar_xyz is not None:
                u_coords = projected_points[:, 0]
                v_coords = projected_points[:, 1]

                u_inner_min = x + 0.35 * box_w
                u_inner_max = x + 0.65 * box_w
                box_mask = (
                    (u_coords >= u_inner_min)
                    & (u_coords <= u_inner_max)
                    & (v_coords >= y)
                    & (v_coords <= y + box_h)
                )
                if not np.any(box_mask):
                    box_mask = (
                        (u_coords >= x + 0.25 * box_w)
                        & (u_coords <= x + 0.75 * box_w)
                        & (v_coords >= y)
                        & (v_coords <= y + box_h)
                    )

                matched_xyz = lidar_xyz[box_mask]
                matched_uv = projected_points[box_mask]
                if len(matched_xyz) > 0:
                    if self.draw_lidar_points:
                        for pt in matched_uv:
                            u, v = int(pt[0]), int(pt[1])
                            #if 0 <= u < image_w and 0 <= v < image_h:
                                #cv2.circle(annotated, (u, v), 3, (0, 0, 255), -1)

                    dists = np.hypot(matched_xyz[:, 0], matched_xyz[:, 1])
                    order = np.argsort(dists)
                    pick = order[len(order) // 2]
                    dist = float(dists[pick])
                    px = -float(matched_xyz[pick, 0])
                    py = -float(matched_xyz[pick, 1])
                    distance_str = f" [{dist:.2f}m]"
                    if dist < closest_person_dist:
                        closest_person_dist = dist
                        closest_person_xy = (px, py)

            cv2.rectangle(
                annotated,
                (x, y),
                (min(image_w - 1, x + box_w), min(image_h - 1, y + box_h)),
                (0, 255, 0),
                2,
            )
            cv2.putText(
                annotated,
                f"Person {confidence:.2f}{distance_str}",
                (x, max(22, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

        now_mono = time.monotonic()
        dt = now_mono - self.prev_infer_time
        self.prev_infer_time = now_mono
        fps = (1.0 / dt) if dt > 0 else 0.0
       

        return annotated, int(len(kept)), closest_person_xy

    def _publish_result(self, frame, person_count):
        encode_ok, encoded = cv2.imencode(
            ".jpg", frame,
            [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
        )
        if not encode_ok:
            raise RuntimeError("OpenCV nie mogło zakodować obrazu JPEG")

        image_msg = CompressedImage()
        image_msg.header.stamp = self.get_clock().now().to_msg()
        image_msg.header.frame_id = "camera"
        image_msg.format = "jpeg"
        image_msg.data = encoded.tobytes()
        self.image_pub.publish(image_msg)

        count_msg = Int32()
        count_msg.data = person_count
        self.count_pub.publish(count_msg)

    def destroy_node(self):
        self._stop_event.set()
        self._new_frame_event.set()
        if hasattr(self, "_capture_thread"):
            self._capture_thread.join(timeout=2.0)
        if hasattr(self, "_inference_thread"):
            self._inference_thread.join(timeout=2.0)
        if hasattr(self, "cap") and self.cap is not None:
            self.cap.release()
        self._cleanup_qnn()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RecognitionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(str(exc))
        else:
            print(f"Nie udało się uruchomić recognition_node: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()