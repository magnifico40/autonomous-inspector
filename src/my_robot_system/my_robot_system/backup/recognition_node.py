#!/usr/bin/env python3
"""ROS 2 Jazzy node (Radxa Q6A):
- Publikuje surowy obraz kamery na /camera/image_raw/compressed (zastępuje camera_node z Jetsona)
- Wykonuje detekcję YOLOv8 na HTP i publikuje /person_detections/compressed oraz /person_detections/count
"""

import ctypes
import os
import subprocess
import threading
import time
from pathlib import Path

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
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32


class RecognitionNode(Node):
    def __init__(self):
        super().__init__("recognition_node")

        default_system_lib = (
            "/home/radxa/qairt/2.42.0.251225/lib/aarch64-ubuntu-gcc9.4/libQnnSystem.so"
        )
        default_pipeline = (
            "libcamerasrc exposure-value=1.5 brightness=0.3 ! "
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
        self.declare_parameter("confidence_threshold", 0.7)
        self.declare_parameter("iou_threshold", 0.45)
        self.declare_parameter("jpeg_quality", 85)

        # Parametry strumienia surowego (/camera/image_raw/compressed - kompatybilność z Jetsonem)
        self.declare_parameter("raw_topic", "/camera/image_raw/compressed")
        self.declare_parameter("raw_jpeg_quality", 50)
        self.declare_parameter("raw_crop_416", True)   # True = wycina środek 720x720 i skaluje do 416x416 jak na Jetsonie
        self.declare_parameter("flip_180", False)      # True = odpowiednik flip-method=2 z Jetsona

        self.qnn_dir = Path(self.get_parameter("qnn_dir").value).expanduser().resolve()
        self.model_path = (self.qnn_dir / self.get_parameter("model_file").value).resolve()
        self.backend_path = (self.qnn_dir / self.get_parameter("backend_file").value).resolve()
        self.system_lib_path = Path(self.get_parameter("system_lib_path").value).expanduser().resolve()
        self.runner_lib_path = (self.qnn_dir / self.get_parameter("runner_lib_file").value).resolve()
        self.inference_hz = max(0.1, float(self.get_parameter("inference_hz").value))
        self.conf_threshold = float(self.get_parameter("confidence_threshold").value)
        self.iou_threshold = float(self.get_parameter("iou_threshold").value)
        self.jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        self.raw_topic = str(self.get_parameter("raw_topic").value)
        self.raw_jpeg_quality = int(self.get_parameter("raw_jpeg_quality").value)
        self.raw_crop_416 = bool(self.get_parameter("raw_crop_416").value)
        self.flip_180 = bool(self.get_parameter("flip_180").value)
        camera_pipeline = str(self.get_parameter("camera_pipeline").value)

        for required_path in (
            self.runner_lib_path,
            self.model_path,
            self.backend_path,
            self.system_lib_path,
        ):
            if not required_path.is_file():
                raise FileNotFoundError(f"Brak wymaganego pliku: {required_path}")

        # Publisher surowego obrazu (odpowiednik camera_node z Jetsona)
        self.raw_image_pub = self.create_publisher(
            CompressedImage, self.raw_topic, 10
        )
        # Publishery detekcji YOLO
        self.image_pub = self.create_publisher(
            CompressedImage, "/person_detections/compressed", 10
        )
        self.count_pub = self.create_publisher(
            Int32, "/person_detections/count", 10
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
            "/person_detections/compressed oraz /person_detections/count"
        )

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
        """Publikuje klatkę na /camera/image_raw/compressed tak jak camera_node na Jetsonie."""
        if self.raw_crop_416 and frame.shape[1] >= 1000 and frame.shape[0] >= 720:
            # Odpowiednik nvvidconv top=0 bottom=720 left=280 right=1000 -> 416x416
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
        """Odczytuje klatki z CSI, publikuje surowy obraz i przekazuje najnowszą klatkę do YOLO."""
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
            if self.flip_180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)

            with self._frame_lock:
                self._latest_frame = frame
                self._frame_sequence += 1
            self._new_frame_event.set()

            # Publikacja surowego obrazu dla reszty systemu robota
            try:
                self._publish_raw_camera_frame(frame)
            except Exception as exc:
                self.get_logger().warning(f"Błąd publikacji raw frame: {exc}")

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
                sequence = self._frame_sequence

            last_sequence = sequence
            last_inference_start = time.monotonic()
            try:
                t0 = time.monotonic()
                annotated, person_count = self._infer_and_annotate(frame)
                infer_ms = (time.monotonic() - t0) * 1000.0
                self._publish_result(annotated, person_count)
                self.get_logger().info(
                    f"Klatka {sequence}: wykryte osoby po NMS = {person_count} ({infer_ms:.1f} ms)"
                )
            except Exception as exc:
                self.get_logger().error(f"Błąd inferencji QNN: {exc}")

    def _run_qnn(self, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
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
            return self._boxes_buf.T.copy(), self._scores_buf.copy()

    def _infer_and_annotate(self, frame):
        boxes, scores = self._run_qnn(frame)
        person_scores = scores[0]
        candidate_ids = np.flatnonzero(person_scores >= self.conf_threshold)

        image_h, image_w = frame.shape[:2]
        nms_boxes = []
        nms_scores = []

        for anchor_id in candidate_ids:
            cx, cy, box_w, box_h = boxes[anchor_id]
            if not np.all(np.isfinite([cx, cy, box_w, box_h])):
                continue
            if box_w <= 0 or box_h <= 0:
                continue

            x1 = (cx - box_w / 2.0) * (image_w / 640.0)
            y1 = (cy - box_h / 2.0) * (image_h / 640.0)
            x2 = (cx + box_w / 2.0) * (image_w / 640.0)
            y2 = (cy + box_h / 2.0) * (image_h / 640.0)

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

        annotated = frame.copy()
        for kept_index in kept:
            index = int(kept_index)
            x, y, box_w, box_h = nms_boxes[index]
            confidence = nms_scores[index]
            cv2.rectangle(
                annotated,
                (x, y),
                (min(image_w - 1, x + box_w), min(image_h - 1, y + box_h)),
                (0, 255, 0),
                2,
            )
            cv2.putText(
                annotated,
                f"Person {confidence:.2f}",
                (x, max(22, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

        return annotated, int(len(kept))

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