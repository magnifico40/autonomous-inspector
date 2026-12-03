import sys
import cv2
import json
import websocket
import threading
import math
import requests
import os
import time
import yaml
from datetime import datetime
from PyQt5.QtWidgets import *
from PyQt5.QtGui import *
from PyQt5.QtCore import *


class VideoStreamThread(QThread):
    change_pixmap_signal = pyqtSignal(QImage)

    def __init__(self, ip):
        super().__init__()
        self.ip = ip
        self.running = True

    def run(self):
        url = f"http://{self.ip}:8000/camera/stream"
        cap = cv2.VideoCapture(url)
        while self.running and cap.isOpened():
            ret, frame = cap.read()
            if ret:
                rgb_image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                h, w, ch = rgb_image.shape
                bytes_per_line = ch * w
                q_img = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888).copy()
                self.change_pixmap_signal.emit(q_img)
            else:
                time.sleep(0.1)
        cap.release()

    def stop(self):
        self.running = False
        self.wait()


class WebSocketThread(QThread):
    telemetry_signal = pyqtSignal(dict)

    def __init__(self, ip):
        super().__init__()
        self.ip = ip
        self.ws = None

    def run(self):
        websocket.enableTrace(False)
        self.ws = websocket.WebSocketApp(
            f"ws://{self.ip}:8000/ws",
            on_message=self.on_message,
            on_error=self.on_error,
            on_close=self.on_close
        )
        self.ws.run_forever()

    def on_message(self, ws, message):
        try:
            data = json.loads(message)
            if data.get("type") == "telemetry":
                self.telemetry_signal.emit(data)
        except Exception:
            pass

    def on_error(self, ws, error):
        pass

    def on_close(self, ws, close_status_code, close_msg):
        pass

    def send_cmd(self, payload):
        if self.ws and self.ws.sock and self.ws.sock.connected:
            self.ws.send(json.dumps(payload))


class AnomalyDialog(QDialog):
    def __init__(self, anomaly, parent=None):
        super().__init__(parent)
        self.anomaly = anomaly
        self.decision = None

        kind_label = "Anomalia cieplna" if anomaly["kind"] == "thermal" else "Wykryta osoba"
        self.setWindowTitle(f"Weryfikacja: {kind_label}")
        self.setMinimumSize(560, 480)

        layout = QVBoxLayout(self)

        ts_str = datetime.fromtimestamp(anomaly["timestamp"]).strftime("%H:%M:%S")
        status_map = {"new": "Oczekuje na decyzję", "accepted": "Zaakceptowana"}
        status_txt = status_map.get(anomaly.get("status", "new"), "Nieznany")

        info = QLabel(
            f"<b>Typ:</b> {kind_label} &nbsp;|&nbsp; "
            f"<b>Czas:</b> {ts_str} &nbsp;|&nbsp; "
            #f"<b>Pozycja:</b> X={anomaly['x']:.2f} m, Y={anomaly['y']:.2f} m &nbsp;|&nbsp; "
            f"<b>Status:</b> {status_txt}"
        )
        layout.addWidget(info)

        self.img_label = QLabel()
        self.img_label.setAlignment(Qt.AlignCenter)
        self.img_label.setMinimumSize(520, 360)
        self.img_label.setStyleSheet("background-color: #111; color: #ccc; border-radius: 4px;")

        file_path = anomaly.get("local_path", "")
        if file_path and os.path.exists(file_path):
            pix = QPixmap(file_path)
            if not pix.isNull():
                self.img_label.setPixmap(pix.scaled(520, 360, Qt.KeepAspectRatio, Qt.SmoothTransformation))
            else:
                self.img_label.setText("Nie udało się wczytać pliku obrazu.")
        else:
            self.img_label.setText("Zdjęcie jeszcze się pobiera lub jest niedostępne.")

        layout.addWidget(self.img_label, stretch=1)

        btn_layout = QHBoxLayout()

        btn_accept = QPushButton("Akceptuj")
        btn_accept.setStyleSheet("background-color: #2E7D32; color: white; font-weight: bold; padding: 8px 16px;")
        btn_accept.clicked.connect(self._accept)

        btn_reject = QPushButton("Odrzuć")
        btn_reject.setStyleSheet("background-color: #C62828; color: white; font-weight: bold; padding: 8px 16px;")
        btn_reject.clicked.connect(self._reject)

        btn_open = QPushButton("Otwórz plik")
        btn_open.setStyleSheet("padding: 8px 12px;")
        btn_open.clicked.connect(self._open_external)

        btn_close = QPushButton("Zamknij")
        btn_close.setStyleSheet("padding: 8px 12px;")
        btn_close.clicked.connect(self.reject)

        btn_layout.addWidget(btn_accept)
        btn_layout.addWidget(btn_reject)
        btn_layout.addStretch()
        btn_layout.addWidget(btn_open)
        btn_layout.addWidget(btn_close)
        layout.addLayout(btn_layout)

    def _accept(self):
        self.decision = "accepted"
        self.accept()

    def _reject(self):
        self.decision = "rejected"
        self.accept()

    def _open_external(self):
        file_path = self.anomaly.get("local_path", "")
        if file_path and os.path.exists(file_path):
            os.startfile(file_path) if hasattr(os, 'startfile') else os.system(f"xdg-open '{file_path}'")


class MapWidget(QWidget):
    nav_goal_signal = pyqtSignal(float, float)
    nav_path_signal = pyqtSignal(list)
    anomaly_clicked_signal = pyqtSignal(object)

    LAYER_CONFIGS = {
        "iaq": (
            "Gaz", "%",
            [
                (0.0, QColor(0, 170, 60)),
                (25.0, QColor(120, 220, 0)),
                (50.0, QColor(255, 220, 0)),
                (75.0, QColor(255, 110, 0)),
                (100.0, QColor(210, 0, 0)),
            ]
        ),
        "temp": (
            "Temperatura", "°C",
            [
                (15.0, QColor(0, 70, 255)),
                (18.0, QColor(0, 200, 255)),
                (21.0, QColor(0, 210, 80)),
                (24.0, QColor(255, 180, 0)),
                (27.0, QColor(230, 0, 0)),
            ]
        ),
        "hum": (
            "Wilgotność", "%",
            [
                (20.0, QColor(230, 110, 0)),
                (35.0, QColor(240, 210, 0)),
                (50.0, QColor(0, 200, 80)),
                (65.0, QColor(0, 190, 240)),
                (80.0, QColor(0, 60, 230)),
            ]
        ),
    }

    def __init__(self):
        super().__init__()
        self.setMinimumSize(600, 520)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)
        self.hovered_point = None
        self.mouse_pos = QPoint(0, 0)
        self.map_res = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_yaw = 0.0
        self.map_image = QImage()
        self.current_map_name = None
        self.active_layer = "iaq"
        self.robot_pose = None
        self.path = []
        self.sensor_data_map = []
        self.last_recorded_pose = None
        self.recording_distance = 0.15
        self.path_ignore_until = 0.0
        self.hotspots = []
        self.person_detections = []
        self.target_goal = None
        self.planned_waypoints = []
        self.active_waypoints = []

    def clear_path(self):
        self.path.clear()
        self.last_recorded_pose = None
        self.update()

    def pause_path_recording(self, seconds=3.0):
        self.path.clear()
        self.last_recorded_pose = None
        self.path_ignore_until = time.monotonic() + seconds
        self.update()

    def clear_sensor_data(self):
        self.sensor_data_map.clear()
        self.hovered_point = None
        self.update()

    def load_map_from_yaml(self, yaml_path):
        try:
            if not os.path.exists(yaml_path):
                return False

            with open(yaml_path, 'r') as f:
                cfg = yaml.safe_load(f)

            self.map_res = float(cfg.get('resolution', 0.05))
            origin = cfg.get('origin', [0.0, 0.0, 0.0])
            self.origin_x = float(origin[0])
            self.origin_y = float(origin[1])
            self.origin_yaw = float(origin[2])

            img_filename = cfg.get('image', '')
            base_dir = os.path.dirname(yaml_path)
            full_img_path = os.path.join(base_dir, img_filename) if base_dir else img_filename

            if os.path.exists(full_img_path):
                self.map_image = QImage(full_img_path)

            file_stem = os.path.splitext(os.path.basename(yaml_path))[0]
            self.current_map_name = file_stem
            self.update()
            return True
        except Exception:
            return False

    def get_transform_params(self):
        if self.map_image.isNull():
            return 1.0, self.width() / 2.0, self.height() / 2.0, 0
        img_w = self.map_image.width()
        img_h = self.map_image.height()
        s = min(self.width() / img_w, self.height() / img_h)
        offset_x = (self.width() - img_w * s) / 2.0
        offset_y = (self.height() - img_h * s) / 2.0
        return s, offset_x, offset_y, img_h

    def get_canvas_pos(self, rx, ry):
        s, offset_x, offset_y, img_h = self.get_transform_params()
        dx = rx - self.origin_x
        dy = ry - self.origin_y
        cos_yaw = math.cos(-self.origin_yaw)
        sin_yaw = math.sin(-self.origin_yaw)
        local_x = dx * cos_yaw - dy * sin_yaw
        local_y = dx * sin_yaw + dy * cos_yaw
        orig_px = local_x / self.map_res
        orig_py = img_h - (local_y / self.map_res)
        cx = orig_px * s + offset_x
        cy = orig_py * s + offset_y
        return int(cx), int(cy)

    def get_ros_pos(self, cx, cy):
        s, offset_x, offset_y, img_h = self.get_transform_params()
        orig_px = (cx - offset_x) / s
        orig_py = (cy - offset_y) / s
        local_x = orig_px * self.map_res
        local_y = (img_h - orig_py) * self.map_res
        cos_yaw = math.cos(self.origin_yaw)
        sin_yaw = math.sin(self.origin_yaw)
        dx = local_x * cos_yaw - local_y * sin_yaw
        dy = local_x * sin_yaw + local_y * cos_yaw
        rx = dx + self.origin_x
        ry = dy + self.origin_y
        return rx, ry

    def update_history(self, x, y, temp, hum, iaq):
        while self.active_waypoints:
            dist = math.hypot(self.active_waypoints[0]['x'] - x, self.active_waypoints[0]['y'] - y)
            if dist < 0.6:
                self.active_waypoints.pop(0)
            else:
                break

        if self.target_goal:
            dist = math.hypot(self.target_goal[0] - x, self.target_goal[1] - y)
            if dist < 0.6:
                self.target_goal = None

        overwrite_radius = 0.1
        nearby_points = [pt for pt in self.sensor_data_map if math.hypot(pt['x'] - x, pt['y'] - y) <= overwrite_radius]

        if nearby_points:
            max_iaq = max(pt['iaq'] for pt in nearby_points)
            max_temp = max(pt['temp'] for pt in nearby_points)
            if iaq > max_iaq or temp > max_temp:
                self.sensor_data_map = [pt for pt in self.sensor_data_map if pt not in nearby_points]
                self.sensor_data_map.append({
                    'x': x, 'y': y,
                    'temp': max(temp, max_temp),
                    'hum': hum,
                    'iaq': max(iaq, max_iaq)
                })
        else:
            self.sensor_data_map.append({'x': x, 'y': y, 'temp': temp, 'hum': hum, 'iaq': iaq})

        if time.monotonic() < self.path_ignore_until:
            self.last_recorded_pose = (x, y)
            return

        if not self.last_recorded_pose:
            self.last_recorded_pose = (x, y)
            self.path.append((x, y))
            return

        dist = math.hypot(x - self.last_recorded_pose[0], y - self.last_recorded_pose[1])
        if dist > 1.0:
            self.last_recorded_pose = (x, y)
            if len(self.path) <= 1:
                self.path = [(x, y)]
            return

        if dist >= self.recording_distance:
            self.path.append((x, y))
            self.last_recorded_pose = (x, y)

    def mouseMoveEvent(self, event):
        self.mouse_pos = event.pos()
        cx, cy = event.x(), event.y()
        rx, ry = self.get_ros_pos(cx, cy)

        closest_pt = None
        min_dist = 0.4

        for pt in self.sensor_data_map:
            dist = math.hypot(pt['x'] - rx, pt['y'] - ry)
            if dist < min_dist:
                min_dist = dist
                closest_pt = pt

        self.hovered_point = closest_pt
        self.update()

    def mousePressEvent(self, event):
        cx, cy = event.x(), event.y()
        rx, ry = self.get_ros_pos(cx, cy)

        for hs in self.hotspots:
            if hs.get("status") != "rejected" and math.hypot(hs['x'] - rx, hs['y'] - ry) < 0.5:
                self.anomaly_clicked_signal.emit(hs)
                return

        for p in self.person_detections:
            if p.get("status") != "rejected" and math.hypot(p['x'] - rx, p['y'] - ry) < 0.5:
                self.anomaly_clicked_signal.emit(p)
                return

        if event.button() == Qt.RightButton:
            self.planned_waypoints.append({"x": rx, "y": ry})
            self.update()

        elif event.button() == Qt.LeftButton:
            if self.planned_waypoints:
                self.planned_waypoints.append({"x": rx, "y": ry})
                self.update()
                self.nav_path_signal.emit(list(self.planned_waypoints))
            else:
                self.target_goal = (rx, ry)
                self.update()
                self.nav_goal_signal.emit(rx, ry)

    def interpolate_color(self, val, min_val, max_val, c1, c2):
        val = max(min_val, min(max_val, val))
        ratio = (val - min_val) / (max_val - min_val) if max_val != min_val else 1.0
        r = int(c1.red() + ratio * (c2.red() - c1.red()))
        g = int(c1.green() + ratio * (c2.green() - c1.green()))
        b = int(c1.blue() + ratio * (c2.blue() - c1.blue()))
        return QColor(r, g, b)

    def get_heat_color(self, layer, val):
        cfg = self.LAYER_CONFIGS.get(layer)
        if not cfg:
            return QColor(0, 0, 0, 0)

        stops = cfg[2]
        if val <= stops[0][0]:
            return stops[0][1]
        if val >= stops[-1][0]:
            return stops[-1][1]

        for i in range(len(stops) - 1):
            v1, c1 = stops[i]
            v2, c2 = stops[i + 1]
            if v1 <= val <= v2:
                return self.interpolate_color(val, v1, v2, c1, c2)
        return stops[-1][1]

    def draw_legend(self, painter):
        cfg = self.LAYER_CONFIGS.get(self.active_layer)
        if not cfg:
            return

        title, unit, stops = cfg
        min_v, max_v = stops[0][0], stops[-1][0]
        mid_v = (min_v + max_v) / 2.0

        def fmt(v):
            return f"{v:.0f}"

        box_w, box_h = 220, 62
        x0 = 12
        y0 = self.height() - box_h - 12

        painter.setPen(QPen(QColor(255, 255, 255, 70), 1))
        painter.setBrush(QColor(20, 20, 20, 200))
        painter.drawRoundedRect(QRectF(x0, y0, box_w, box_h), 8, 8)

        painter.setPen(QColor(255, 255, 255))
        painter.setFont(QFont("Arial", 9, QFont.Bold))
        painter.drawText(QRectF(x0 + 10, y0 + 5, box_w - 20, 16), Qt.AlignLeft | Qt.AlignVCenter, f"{title} [{unit}]")

        bar_rect = QRectF(x0 + 10, y0 + 24, box_w - 20, 14)
        grad = QLinearGradient(bar_rect.left(), 0, bar_rect.right(), 0)
        span = max_v - min_v if max_v != min_v else 1.0
        for v, col in stops:
            grad.setColorAt((v - min_v) / span, col)

        painter.setPen(QPen(QColor(255, 255, 255, 120), 1))
        painter.setBrush(QBrush(grad))
        painter.drawRoundedRect(bar_rect, 3, 3)

        painter.setPen(QColor(230, 230, 230))
        painter.setFont(QFont("Arial", 8))
        lbl_rect = QRectF(x0 + 10, y0 + 41, box_w - 20, 16)
        painter.drawText(lbl_rect, Qt.AlignLeft | Qt.AlignVCenter, fmt(min_v))
        painter.drawText(lbl_rect, Qt.AlignHCenter | Qt.AlignVCenter, fmt(mid_v))
        painter.drawText(lbl_rect, Qt.AlignRight | Qt.AlignVCenter, fmt(max_v))

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        if not self.map_image.isNull():
            s, offset_x, offset_y, img_h = self.get_transform_params()
            target_rect = QRectF(offset_x, offset_y, self.map_image.width() * s, img_h * s)
            painter.drawImage(target_rect, self.map_image)
        else:
            painter.fillRect(self.rect(), QColor(220, 220, 220))

        if self.active_layer != "none":
            painter.setPen(Qt.NoPen)
            for pt in self.sensor_data_map:
                cx, cy = self.get_canvas_pos(pt['x'], pt['y'])
                val = pt[self.active_layer]
                base_color = self.get_heat_color(self.active_layer, val)

                radius = 26
                gradient = QRadialGradient(cx, cy, radius)
                center_color = QColor(base_color)
                center_color.setAlpha(110)
                mid_color = QColor(base_color)
                mid_color.setAlpha(65)
                edge_color = QColor(base_color)
                edge_color.setAlpha(0)

                gradient.setColorAt(0.0, center_color)
                gradient.setColorAt(0.55, mid_color)
                gradient.setColorAt(1.0, edge_color)
                painter.setBrush(QBrush(gradient))
                painter.drawEllipse(QPoint(cx, cy), radius, radius)

        if len(self.path) > 1:
            painter.setPen(QPen(QColor(0, 0, 255, 160), 2, Qt.SolidLine))
            poly = QPolygon()
            for pt in self.path:
                cx, cy = self.get_canvas_pos(pt[0], pt[1])
                poly.append(QPoint(cx, cy))
            painter.drawPolyline(poly)

        for hs in self.hotspots:
            if hs.get("status") == "rejected":
                continue
            cx, cy = self.get_canvas_pos(hs['x'], hs['y'])
            poly = QPolygonF([QPointF(cx, cy - 11), QPointF(cx - 11, cy + 6), QPointF(cx + 11, cy + 6)])
            if hs.get("status") == "accepted":
                painter.setBrush(QColor(255, 140, 0))
                painter.setPen(QPen(QColor(0, 200, 0), 3))
            else:
                painter.setBrush(QColor(255, 165, 0))
                painter.setPen(QPen(QColor(255, 0, 0), 2))
            painter.drawPolygon(poly)

        for p in self.person_detections:
            if p.get("status") == "rejected":
                continue
            cx, cy = self.get_canvas_pos(p['x'], p['y'])
            painter.setBrush(QColor(0, 220, 120))
            pen_color = QColor(0, 255, 0) if p.get("status") == "accepted" else QColor(0, 80, 0)
            painter.setPen(QPen(pen_color, 3 if p.get("status") == "accepted" else 2))
            painter.drawEllipse(QPoint(cx, cy), 8, 8)

        if self.target_goal:
            cx, cy = self.get_canvas_pos(self.target_goal[0], self.target_goal[1])
            painter.setPen(QPen(QColor(255, 0, 255), 3))
            painter.drawLine(cx - 10, cy - 10, cx + 10, cy + 10)
            painter.drawLine(cx - 10, cy + 10, cx + 10, cy - 10)

        if self.robot_pose:
            cx, cy = self.get_canvas_pos(self.robot_pose['x'], self.robot_pose['y'])
            yaw = self.robot_pose['yaw']
            visual_yaw = yaw - self.origin_yaw
            painter.setBrush(QColor(0, 0, 255))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(QPoint(cx, cy), 6, 6)
            end_x = cx + 15 * math.cos(visual_yaw)
            end_y = cy - 15 * math.sin(visual_yaw)
            painter.setPen(QPen(QColor(255, 0, 0), 3))
            painter.drawLine(cx, cy, int(end_x), int(end_y))

        if self.active_waypoints:
            painter.setPen(QPen(QColor(0, 200, 0), 2, Qt.DashLine))
            poly = QPolygon()
            if self.robot_pose:
                rcx, rcy = self.get_canvas_pos(self.robot_pose['x'], self.robot_pose['y'])
                poly.append(QPoint(rcx, rcy))
            for wp in self.active_waypoints:
                px, py = self.get_canvas_pos(wp['x'], wp['y'])
                poly.append(QPoint(px, py))
                painter.setBrush(QColor(0, 200, 0))
                painter.drawEllipse(QPoint(px, py), 5, 5)
            painter.drawPolyline(poly)

        if self.planned_waypoints:
            painter.setPen(QPen(QColor(200, 200, 0), 2, Qt.DotLine))
            poly = QPolygon()
            for wp in self.planned_waypoints:
                px, py = self.get_canvas_pos(wp['x'], wp['y'])
                poly.append(QPoint(px, py))
                painter.setBrush(QColor(200, 200, 0))
                painter.drawEllipse(QPoint(px, py), 4, 4)
            painter.drawPolyline(poly)

        if self.active_layer != "none":
            self.draw_legend(painter)

        if self.hovered_point:
            hx, hy = self.mouse_pos.x(), self.mouse_pos.y()
            lines = [
                f"Gaz: {self.hovered_point['iaq']:.1f} %",
                f"Temp: {self.hovered_point['temp']:.1f} °C",
                f"Wilg: {self.hovered_point['hum']:.1f} %"
            ]

            box_w, box_h = 145, 75
            offset_x, offset_y = 15, 15

            if hx + offset_x + box_w > self.width():
                hx -= (box_w + offset_x * 2)
            if hy + offset_y + box_h > self.height():
                hy -= (box_h + offset_y * 2)

            tooltip_rect = QRectF(hx + offset_x, hy + offset_y, box_w, box_h)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(20, 20, 20, 215))
            painter.drawRoundedRect(tooltip_rect, 8, 8)

            painter.setPen(QColor(255, 255, 255))
            font = QFont("Arial", 10, QFont.Bold)
            painter.setFont(font)
            text_rect = tooltip_rect.adjusted(10, 10, -10, -10)
            painter.drawText(text_rect, Qt.AlignLeft | Qt.AlignTop, "\n".join(lines))


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Pulpit Inspekcyjny")
        self.setGeometry(60, 40, 1440, 860)
        self.ip_address = "100.87.238.102"

        base_dir = os.path.dirname(os.path.abspath(__file__))

        self.reports_dir = os.path.join(base_dir, "Inspekcje_Zdjecia")
        os.makedirs(self.reports_dir, exist_ok=True)

        self.local_maps_dir = os.path.join(base_dir, "Mapy_Robot")
        os.makedirs(self.local_maps_dir, exist_ok=True)

        self.ws_thread = None
        self.video_thread = None
        self.current_running_task = None
        self.last_video_image = None
        self.estop_active = False
        self._anomaly_counter = 0

        self.pressed_keys = set()
        self.wasd_buttons = {}
        self.cur_linear = 0.0
        self.cur_angular = 0.0
        self.max_linear = 0.5
        self.max_angular = 1.0
        self.lin_accel = 1.0
        self.lin_decel = 2.0
        self.ang_accel = 2.0
        self.ang_decel = 4.0
        self.control_dt = 0.05
        self.was_moving = False

        self.control_timer = QTimer(self)
        self.control_timer.timeout.connect(self.update_keyboard_control)
        self.control_timer.start(int(self.control_dt * 1000))

        self.init_ui()
        self.load_latest_map()

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        left_panel = QVBoxLayout()

        ip_layout = QHBoxLayout()
        self.ip_input = QLineEdit(self.ip_address)
        btn_connect = QPushButton("Połącz")
        btn_connect.setFocusPolicy(Qt.NoFocus)
        btn_connect.clicked.connect(self.connect_robot)
        ip_layout.addWidget(QLabel("IP Robota:"))
        ip_layout.addWidget(self.ip_input)
        ip_layout.addWidget(btn_connect)
        left_panel.addLayout(ip_layout)

        self.video_label = QLabel("Oczekiwanie na strumień wideo...")
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setMinimumSize(640, 480)
        self.video_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.video_label.setStyleSheet("background-color: black; color: white; border-radius: 4px;")
        left_panel.addWidget(self.video_label, stretch=3)

        bottom_left = QHBoxLayout()

        ctrl_box = QGroupBox("Sterowanie ręczne")
        ctrl_layout = QVBoxLayout()

        wasd_grid = QGridLayout()
        wasd_grid.setSpacing(6)
        btn_defs = [
            (Qt.Key_W, "W", 0, 1),
            (Qt.Key_A, "A", 1, 0),
            (Qt.Key_S, "S", 1, 1),
            (Qt.Key_D, "D", 1, 2),
        ]
        for key_code, label, r, c in btn_defs:
            btn = QPushButton(label)
            btn.setFixedSize(64, 54)
            btn.setFocusPolicy(Qt.NoFocus)
            btn.setStyleSheet(self._wasd_style(False))
            btn.pressed.connect(lambda k=key_code: self._on_wasd_press(k))
            btn.released.connect(lambda k=key_code: self._on_wasd_release(k))
            wasd_grid.addWidget(btn, r, c)
            self.wasd_buttons[key_code] = btn

        ctrl_layout.addLayout(wasd_grid)

        self.btn_estop = QPushButton("STOP AWARYJNY")
        self.btn_estop.setFocusPolicy(Qt.NoFocus)
        self.btn_estop.setMinimumHeight(46)
        self.btn_estop.clicked.connect(self.toggle_estop)
        self._update_estop_button_ui()
        ctrl_layout.addWidget(self.btn_estop)

        ctrl_box.setLayout(ctrl_layout)
        bottom_left.addWidget(ctrl_box, stretch=1)

        anom_box = QGroupBox("Lista anomalii")
        anom_layout = QVBoxLayout()

        self.anomaly_list = QListWidget()
        self.anomaly_list.setFocusPolicy(Qt.NoFocus)
        self.anomaly_list.itemClicked.connect(self.on_anomaly_list_clicked)
        anom_layout.addWidget(self.anomaly_list)

        anom_box.setLayout(anom_layout)
        bottom_left.addWidget(anom_box, stretch=2)

        left_panel.addLayout(bottom_left, stretch=1)

        right_panel = QVBoxLayout()

        map_box = QGroupBox("Mapa i Nawigacja")
        map_layout = QVBoxLayout()

        map_btn_row = QHBoxLayout()
        btn_load_map = QPushButton("Wczytaj mapę")
        btn_load_map.setFocusPolicy(Qt.NoFocus)
        btn_load_map.clicked.connect(self.select_map_file)

        btn_clear_path = QPushButton("Wyczyść ścieżkę")
        btn_clear_path.setFocusPolicy(Qt.NoFocus)
        btn_clear_path.clicked.connect(self.clear_robot_path)

        btn_clear_layers = QPushButton("Wyczyść warstwy danych")
        btn_clear_layers.setFocusPolicy(Qt.NoFocus)
        btn_clear_layers.clicked.connect(self.clear_sensor_layers)

        map_btn_row.addWidget(btn_load_map, stretch=2)
        map_btn_row.addWidget(btn_clear_path, stretch=1)
        map_btn_row.addWidget(btn_clear_layers, stretch=1)
        map_layout.addLayout(map_btn_row)

        self.lbl_map_name = QLabel("Aktywna mapa: Brak")
        self.lbl_map_name.setStyleSheet("color: gray;")
        map_layout.addWidget(self.lbl_map_name)

        layer_layout = QHBoxLayout()
        layer_layout.addWidget(QLabel("Warstwa:"))
        self.layer_combo = QComboBox()
        self.layer_combo.setFocusPolicy(Qt.NoFocus)
        self.layer_combo.addItems(["Zanieczyszczenie powietrza", "Temperatura", "Wilgotność", "Brak"])
        self.layer_combo.currentIndexChanged.connect(self.change_map_layer)
        layer_layout.addWidget(self.layer_combo)
        map_layout.addLayout(layer_layout)
        map_box.setLayout(map_layout)
        right_panel.addWidget(map_box)

        nodes_box = QGroupBox("Tryb nawigacji")
        nodes_layout = QGridLayout()

        self.btn_start_slam = QPushButton("Uruchom SLAM")
        self.btn_start_slam.setFocusPolicy(Qt.NoFocus)
        self.btn_start_slam.setStyleSheet("background-color: #388E3C; color: white; font-weight: bold;")
        self.btn_start_slam.clicked.connect(lambda: self.manage_node("slam", "start"))

        self.btn_stop_slam = QPushButton("Zatrzymaj SLAM")
        self.btn_stop_slam.setFocusPolicy(Qt.NoFocus)
        self.btn_stop_slam.setEnabled(False)
        self.btn_stop_slam.clicked.connect(lambda: self.manage_node("slam", "stop"))

        self.btn_start_loc = QPushButton("Uruchom lokalizację")
        self.btn_start_loc.setFocusPolicy(Qt.NoFocus)
        self.btn_start_loc.setStyleSheet("background-color: #1976D2; color: white; font-weight: bold;")
        self.btn_start_loc.clicked.connect(lambda: self.manage_node("localization", "start"))

        self.btn_stop_loc = QPushButton("Zatrzymaj lokalizację")
        self.btn_stop_loc.setFocusPolicy(Qt.NoFocus)
        self.btn_stop_loc.setEnabled(False)
        self.btn_stop_loc.clicked.connect(lambda: self.manage_node("localization", "stop"))

        self.btn_save_map = QPushButton("Zapisz i pobierz mapę")
        self.btn_save_map.setFocusPolicy(Qt.NoFocus)
        self.btn_save_map.setStyleSheet("background-color: #F57C00; color: white; font-weight: bold;")
        self.btn_save_map.clicked.connect(self.save_and_download_map)

        nodes_layout.addWidget(self.btn_start_slam, 0, 0)
        nodes_layout.addWidget(self.btn_stop_slam, 0, 1)
        nodes_layout.addWidget(self.btn_start_loc, 1, 0)
        nodes_layout.addWidget(self.btn_stop_loc, 1, 1)
        nodes_layout.addWidget(self.btn_save_map, 2, 0, 1, 2)

        self.lbl_node_status = QLabel("Status: Bezczynny")
        nodes_layout.addWidget(self.lbl_node_status, 3, 0, 1, 2)
        nodes_box.setLayout(nodes_layout)
        right_panel.addWidget(nodes_box)

        self.battery_bar = QProgressBar()
        self.battery_bar.setRange(0, 100)
        self.battery_bar.setValue(0)
        self.battery_bar.setFormat("Bateria: -- V | -- %")
        font = QFont()
        font.setPointSize(11)
        font.setBold(True)
        self.battery_bar.setFont(font)
        self.battery_bar.setStyleSheet(
            "QProgressBar { text-align: center; } QProgressBar::chunk { background-color: gray; }")
        right_panel.addWidget(self.battery_bar)

        self.map_widget = MapWidget()
        self.map_widget.nav_goal_signal.connect(self.send_nav_goal)
        self.map_widget.nav_path_signal.connect(self.send_nav_path)
        self.map_widget.anomaly_clicked_signal.connect(self.review_anomaly)
        right_panel.addWidget(self.map_widget, stretch=1)

        main_layout.addLayout(left_panel, stretch=5)
        main_layout.addLayout(right_panel, stretch=5)

    def load_latest_map(self):
        if not os.path.isdir(self.local_maps_dir):
            return
        yaml_files = [
            os.path.join(self.local_maps_dir, f)
            for f in os.listdir(self.local_maps_dir)
            if f.lower().endswith(".yaml")
        ]
        if not yaml_files:
            return
        latest_yaml = max(yaml_files, key=os.path.getmtime)
        if self.map_widget.load_map_from_yaml(latest_yaml):
            self.lbl_map_name.setText(f"Aktywna mapa: {self.map_widget.current_map_name}")
            self.lbl_map_name.setStyleSheet("color: green; font-weight: bold;")

    def _wasd_style(self, active):
        if active:
            return (
                "QPushButton { background-color: #1976D2; color: white; font-weight: bold; "
                "font-size: 13px; border: 2px solid #0D47A1; border-radius: 6px; }"
            )
        return (
            "QPushButton { background-color: #ECEFF1; color: #263238; font-weight: bold; "
            "font-size: 13px; border: 1px solid #B0BEC5; border-radius: 6px; }"
            "QPushButton:hover { background-color: #CFD8DC; }"
        )

    def _on_wasd_press(self, key_code):
        if self.estop_active:
            return
        self.pressed_keys.add(key_code)
        if key_code in self.wasd_buttons:
            self.wasd_buttons[key_code].setStyleSheet(self._wasd_style(True))

    def _on_wasd_release(self, key_code):
        self.pressed_keys.discard(key_code)
        if key_code in self.wasd_buttons:
            self.wasd_buttons[key_code].setStyleSheet(self._wasd_style(False))

    def _update_estop_button_ui(self):
        if self.estop_active:
            self.btn_estop.setText("WZNÓW PRACĘ")
            self.btn_estop.setStyleSheet(
                "background-color: #2E7D32; color: white; font-weight: bold; font-size: 13px; border-radius: 5px;"
            )
        else:
            self.btn_estop.setText("STOP AWARYJNY")
            self.btn_estop.setStyleSheet(
                "background-color: #D32F2F; color: white; font-weight: bold; font-size: 13px; border-radius: 5px;"
            )

    def clear_robot_path(self):
        self.map_widget.clear_path()

    def clear_sensor_layers(self):
        self.map_widget.clear_sensor_data()

    def _find_anomaly_by_id(self, anom_id):
        for collection in (self.map_widget.hotspots, self.map_widget.person_detections):
            for entry in collection:
                if entry.get("id") == anom_id:
                    return entry
        return None

    def set_anomaly_status(self, anomaly, status):
        target = self._find_anomaly_by_id(anomaly.get("id")) if isinstance(anomaly, dict) else None
        if target is not None:
            target["status"] = status
        elif isinstance(anomaly, dict):
            anomaly["status"] = status
        self.refresh_anomaly_list()
        self.map_widget.update()

    def refresh_anomaly_list(self):
        self.anomaly_list.clear()
        all_anomalies = [a for a in (self.map_widget.hotspots + self.map_widget.person_detections)
                         if a.get("status") != "rejected"]
        all_anomalies.sort(key=lambda a: a.get("timestamp", 0), reverse=True)

        for anom in all_anomalies:
            ts_str = datetime.fromtimestamp(anom["timestamp"]).strftime("%H:%M:%S")
            kind_txt = "Termo" if anom["kind"] == "thermal" else "Osoba"
            is_accepted = anom.get("status") == "accepted"
            status_tag = "[OK]" if is_accepted else "[NOWA]"

            item = QListWidgetItem()
            item.setData(Qt.UserRole, anom["id"])

            row_widget = QWidget()
            row_layout = QHBoxLayout(row_widget)
            row_layout.setContentsMargins(6, 3, 6, 3)
            row_layout.setSpacing(6)

            lbl = QLabel(f"{ts_str} | {kind_txt} | {status_tag}")
            if is_accepted:
                lbl.setStyleSheet("color: #2E7D32; font-weight: bold;")
            else:
                color = "#C62828" if anom["kind"] == "thermal" else "#1565C0"
                lbl.setStyleSheet(f"color: {color}; font-weight: bold;")
            row_layout.addWidget(lbl, stretch=1)

            if not is_accepted:
                btn_acc = QPushButton("OK")
                btn_acc.setToolTip("Akceptuj anomalię")
                btn_acc.setFixedSize(36, 24)
                btn_acc.setFocusPolicy(Qt.NoFocus)
                btn_acc.setStyleSheet(
                    "QPushButton { background-color: #2E7D32; color: white; font-weight: bold; border-radius: 4px; }"
                    "QPushButton:hover { background-color: #1B5E20; }"
                )
                btn_acc.clicked.connect(lambda _, a=anom: self.set_anomaly_status(a, "accepted"))
                row_layout.addWidget(btn_acc)

            btn_rej = QPushButton("X")
            btn_rej.setToolTip("Odrzuć anomalię")
            btn_rej.setFixedSize(28, 24)
            btn_rej.setFocusPolicy(Qt.NoFocus)
            btn_rej.setStyleSheet(
                "QPushButton { background-color: #C62828; color: white; font-weight: bold; border-radius: 4px; }"
                "QPushButton:hover { background-color: #8E0000; }"
            )
            btn_rej.clicked.connect(lambda _, a=anom: self.set_anomaly_status(a, "rejected"))
            row_layout.addWidget(btn_rej)

            item.setSizeHint(row_widget.sizeHint())
            self.anomaly_list.addItem(item)
            self.anomaly_list.setItemWidget(item, row_widget)

    def on_anomaly_list_clicked(self, item):
        anom_id = item.data(Qt.UserRole)
        anom = self._find_anomaly_by_id(anom_id)
        if anom:
            self.review_anomaly(anom)

    def review_anomaly(self, anomaly):
        target = self._find_anomaly_by_id(anomaly.get("id")) if isinstance(anomaly, dict) else None
        if target is None:
            target = anomaly
        dlg = AnomalyDialog(target, self)
        if dlg.exec_() == QDialog.Accepted and dlg.decision:
            self.set_anomaly_status(target, dlg.decision)

    def select_map_file(self):
        options = QFileDialog.Options()
        filepath, _ = QFileDialog.getOpenFileName(
            self,
            "Wybierz plik konfiguracji mapy",
            self.local_maps_dir,
            "Pliki YAML (*.yaml);;Wszystkie pliki (*)",
            options=options
        )
        if filepath:
            success = self.map_widget.load_map_from_yaml(filepath)
            if success:
                self.lbl_map_name.setText(f"Aktywna mapa: {self.map_widget.current_map_name}")
                self.lbl_map_name.setStyleSheet("color: green; font-weight: bold;")
                self.map_widget.path = []
                self.map_widget.last_recorded_pose = None
                self.map_widget.sensor_data_map = []
                self.map_widget.hotspots = []
                self.map_widget.person_detections = []
                self.refresh_anomaly_list()

    def save_and_download_map(self):
        name, ok = QInputDialog.getText(self, "Zapis Mapy", "Podaj nazwę mapy:")
        if ok and name:
            QMessageBox.information(self, "Pobieranie", "Rozpoczęto zapis i pobieranie. Proszę czekać...")
            threading.Thread(target=self._process_map_download, args=(name,)).start()

    def _process_map_download(self, name):
        try:
            url_save = f"http://{self.ip_address}:8000/api/map/save"
            r_save = requests.post(url_save, data={"name": name}, timeout=20)

            if r_save.status_code == 200:
                for ext in ["yaml", "pgm"]:
                    url_file = f"http://{self.ip_address}:8000/api/map/file/{name}/{ext}"
                    r_file = requests.get(url_file, timeout=10)
                    if r_file.status_code == 200:
                        file_path = os.path.join(self.local_maps_dir, f"{name}.{ext}")
                        with open(file_path, 'wb') as f:
                            f.write(r_file.content)

                QMetaObject.invokeMethod(self, "on_map_downloaded", Qt.QueuedConnection,
                                         Q_ARG(str, os.path.join(self.local_maps_dir, f"{name}.yaml")))
        except Exception:
            pass

    @pyqtSlot(str)
    def on_map_downloaded(self, yaml_path):
        QMessageBox.information(self, "Sukces", f"Mapa została zapisana i pobrana do:\n{self.local_maps_dir}")
        success = self.map_widget.load_map_from_yaml(yaml_path)
        if success:
            self.lbl_map_name.setText(f"Aktywna mapa: {self.map_widget.current_map_name}")
            self.lbl_map_name.setStyleSheet("color: green; font-weight: bold;")
            self.map_widget.path = []
            self.map_widget.last_recorded_pose = None
            self.map_widget.sensor_data_map = []
            self.map_widget.hotspots = []
            self.map_widget.person_detections = []
            self.refresh_anomaly_list()

    def manage_node(self, task, action):
        if not self.ws_thread or not self.ws_thread.ws or not self.ws_thread.ws.sock or not self.ws_thread.ws.sock.connected:
            QMessageBox.warning(self, "Błąd", "Brak połączenia WebSocket z robotem.")
            return

        if task == "localization" and action == "start":
            if not self.map_widget.current_map_name:
                QMessageBox.warning(self, "Brak mapy", "Najpierw wczytaj plik mapy.")
                return

        payload = {
            "type": "launch",
            "task": task,
            "action": action
        }

        if task == "localization" and action == "start":
            payload["map_name"] = self.map_widget.current_map_name

        self.ws_thread.send_cmd(payload)

        if action == "start":
            self.current_running_task = task
            self.btn_start_slam.setEnabled(False)
            self.btn_start_loc.setEnabled(False)
            if task == "slam":
                self.btn_stop_slam.setEnabled(True)
                self.lbl_node_status.setText("Status: SLAM")
                self.lbl_node_status.setStyleSheet("color: #388E3C; font-weight: bold;")
            elif task == "localization":
                self.map_widget.pause_path_recording(3.0)
                self.btn_stop_loc.setEnabled(True)
                self.lbl_node_status.setText(f"Status: Lokalizacja - {self.map_widget.current_map_name}")
                self.lbl_node_status.setStyleSheet("color: #1976D2; font-weight: bold;")

        elif action == "stop":
            self.current_running_task = None
            self.btn_start_slam.setEnabled(True)
            self.btn_start_loc.setEnabled(True)
            self.btn_stop_slam.setEnabled(False)
            self.btn_stop_loc.setEnabled(False)
            self.lbl_node_status.setText("Status: Bezczynny")
            self.lbl_node_status.setStyleSheet("color: black;")

    def change_map_layer(self, index):
        layers_map = ["iaq", "temp", "hum", "none"]
        self.map_widget.active_layer = layers_map[index]
        self.map_widget.update()

    def connect_robot(self):
        self.ip_address = self.ip_input.text().strip()

        if self.video_thread:
            self.video_thread.stop()
        self.video_thread = VideoStreamThread(self.ip_address)
        self.video_thread.change_pixmap_signal.connect(self.update_video)
        self.video_thread.start()

        if self.ws_thread:
            self.ws_thread.terminate()
        self.ws_thread = WebSocketThread(self.ip_address)
        self.ws_thread.telemetry_signal.connect(self.handle_telemetry)
        self.ws_thread.start()

        self.setFocus()

    def _render_video_frame(self):
        if self.last_video_image is not None and not self.last_video_image.isNull():
            scaled = QPixmap.fromImage(self.last_video_image).scaled(
                self.video_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.video_label.setPixmap(scaled)

    @pyqtSlot(QImage)
    def update_video(self, image):
        self.last_video_image = image
        self._render_video_frame()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._render_video_frame()

    @pyqtSlot(dict)
    def handle_telemetry(self, data):
        sensors = data.get("sensors", {})

        temp = sensors.get('temperature', 0)
        hum = sensors.get('humidity', 0)
        iaq = max(0.0, min(100.0, float(sensors.get('iaq', 0))))

        hum_pct = hum * 100.0

        bat_v = sensors.get('battery_v', 0.0)
        bat_pct = int(sensors.get('battery_pct', 0.0))

        self.battery_bar.setValue(bat_pct)
        self.battery_bar.setFormat(f"Bateria: {bat_v:.1f} V | {bat_pct}%")

        if bat_pct < 20:
            self.battery_bar.setStyleSheet(
                "QProgressBar { text-align: center; } QProgressBar::chunk { background-color: #D32F2F; }")
        elif bat_pct < 50:
            self.battery_bar.setStyleSheet(
                "QProgressBar { text-align: center; } QProgressBar::chunk { background-color: #F57C00; }")
        else:
            self.battery_bar.setStyleSheet(
                "QProgressBar { text-align: center; } QProgressBar::chunk { background-color: #388E3C; }")

        pose = data.get("pose")
        if pose:
            self.map_widget.robot_pose = pose
            self.map_widget.update_history(pose['x'], pose['y'], temp, hum_pct, iaq)

        incoming_hotspots = data.get("hotspots", [])
        for hs in incoming_hotspots:
            exists = any(
                math.hypot(existing['x'] - hs['x'], existing['y'] - hs['y']) < 0.3
                for existing in self.map_widget.hotspots
                if existing.get("status") != "rejected"
            )
            if not exists:
                timestamp = hs['timestamp']
                local_path = os.path.join(self.reports_dir, f"anomalia_{timestamp}.jpg")

                threading.Thread(target=self.download_anomaly_image, args=(timestamp, local_path)).start()

                self._anomaly_counter += 1
                hs['id'] = self._anomaly_counter
                hs['local_path'] = local_path
                hs['kind'] = 'thermal'
                hs['status'] = 'new'
                self.map_widget.hotspots.append(hs)
                self.refresh_anomaly_list()
                self.map_widget.update()
                QMessageBox.warning(self, "ZAGROŻENIE",
                                    f"Wykryto anomalię cieplną.\nZapisywanie zdjęcia do:\n{local_path}")

        incoming_persons = data.get("persons", [])
        for p in incoming_persons:
            exists = any(
                math.hypot(existing['x'] - p['x'], existing['y'] - p['y']) < 0.5
                for existing in self.map_widget.person_detections
                if existing.get("status") != "rejected"
            )

            if not exists:
                timestamp = p['timestamp']
                local_path = os.path.join(self.reports_dir, f"osoba_{timestamp}.jpg")

                threading.Thread(target=self.download_person_image, args=(local_path,)).start()

                self._anomaly_counter += 1
                p['id'] = self._anomaly_counter
                p['local_path'] = local_path
                p['kind'] = 'person'
                p['status'] = 'new'
                self.map_widget.person_detections.append(p)
                self.refresh_anomaly_list()
                self.map_widget.update()
                #QMessageBox.information(self, "WYKRYTO CZŁOWIEKA", f"Wykryto człowieka.\nZapisywanie zdjęcia do:\n{local_path}")

        self.map_widget.update()

    def download_anomaly_image(self, timestamp, local_path):
        url = f"http://{self.ip_address}:8000/api/latest_anomaly_image"
        try:
            r = requests.get(url, timeout=5)
            if r.status_code == 200:
                with open(local_path, 'wb') as f:
                    f.write(r.content)
        except Exception:
            pass

    def download_person_image(self, local_path):
        url = f"http://{self.ip_address}:8000/api/latest_person_image"
        try:
            r = requests.get(url, timeout=5)
            if r.status_code == 200:
                with open(local_path, 'wb') as f:
                    f.write(r.content)
        except Exception:
            pass

    def _ramp(self, current, target, accel, decel, dt):
        step = (accel if abs(target) > abs(current) and current * target >= 0 else decel) * dt
        diff = target - current
        if abs(diff) <= step:
            return target
        return current + math.copysign(step, diff)

    def update_keyboard_control(self):
        if self.estop_active:
            return

        target_linear = 0.0
        if Qt.Key_W in self.pressed_keys:
            target_linear += self.max_linear
        if Qt.Key_S in self.pressed_keys:
            target_linear -= self.max_linear

        target_angular = 0.0
        if Qt.Key_A in self.pressed_keys:
            target_angular += self.max_angular
        if Qt.Key_D in self.pressed_keys:
            target_angular -= self.max_angular

        self.cur_linear = self._ramp(self.cur_linear, target_linear, self.lin_accel, self.lin_decel, self.control_dt)
        self.cur_angular = self._ramp(self.cur_angular, target_angular, self.ang_accel, self.ang_decel, self.control_dt)

        is_moving = (
            abs(self.cur_linear) > 1e-3
            or abs(self.cur_angular) > 1e-3
            or bool(self.pressed_keys)
        )

        if is_moving:
            self.send_cmd_vel(self.cur_linear, self.cur_angular)
            self.was_moving = True
        elif self.was_moving:
            self.send_cmd_vel(0.0, 0.0)
            self.was_moving = False

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() in (Qt.Key_W, Qt.Key_S, Qt.Key_A, Qt.Key_D):
            self._on_wasd_press(event.key())

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() in (Qt.Key_W, Qt.Key_S, Qt.Key_A, Qt.Key_D):
            self._on_wasd_release(event.key())

    def focusOutEvent(self, event):
        for k in list(self.pressed_keys):
            self._on_wasd_release(k)
        super().focusOutEvent(event)

    def send_cmd_vel(self, linear, angular):
        if self.estop_active:
            return
        if self.ws_thread:
            self.ws_thread.send_cmd({"type": "cmd_vel", "linear_x": linear, "angular_z": angular})
            if self.map_widget.target_goal or self.map_widget.active_waypoints or self.map_widget.planned_waypoints:
                self.map_widget.target_goal = None
                self.map_widget.active_waypoints.clear()
                self.map_widget.planned_waypoints.clear()
                self.map_widget.update()

    def toggle_estop(self):
        if not self.estop_active:
            self.estop_active = True
            for k in list(self.pressed_keys):
                self._on_wasd_release(k)
            self.cur_linear = 0.0
            self.cur_angular = 0.0
            self.was_moving = False
            if self.ws_thread:
                self.ws_thread.send_cmd({"type": "estop"})
            self.map_widget.target_goal = None
            self.map_widget.active_waypoints.clear()
            self.map_widget.planned_waypoints.clear()
            self.map_widget.update()
        else:
            self.estop_active = False
            if self.ws_thread:
                self.ws_thread.send_cmd({"type": "estop_release"})
        self._update_estop_button_ui()

    def send_nav_goal(self, x, y):
        if self.estop_active:
            QMessageBox.warning(self, "STOP AWARYJNY", "Najpierw odstopuj robota, aby wysłać cel nawigacyjny.")
            self.map_widget.target_goal = None
            self.map_widget.update()
            return

        reply = QMessageBox.question(
            self,
            "Zatwierdź cel nawigacyjny",
            f"Czy wysłać robota do punktu:\nX = {x:.2f} m, Y = {y:.2f} m?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.Yes
        )

        if reply == QMessageBox.Yes:
            self.map_widget.active_waypoints.clear()
            self.map_widget.update()
            if self.ws_thread:
                self.ws_thread.send_cmd({"type": "nav_goal", "x": x, "y": y})
        else:
            self.map_widget.target_goal = None
            self.map_widget.update()

    def send_nav_path(self, waypoints):
        if self.estop_active:
            QMessageBox.warning(self, "STOP AWARYJNY", "Najpierw odstopuj robota, aby wysłać trasę nawigacyjną.")
            self.map_widget.planned_waypoints.clear()
            self.map_widget.update()
            return

        last_wp = waypoints[-1]
        reply = QMessageBox.question(
            self,
            "Zatwierdź trasę nawigacyjną",
            f"Czy wysłać zadaną trasę?\nLiczba punktów: {len(waypoints)}\n"
            f"Punkt docelowy: X = {last_wp['x']:.2f} m, Y = {last_wp['y']:.2f} m",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.Yes
        )

        if reply == QMessageBox.Yes:
            self.map_widget.active_waypoints = list(waypoints)
            self.map_widget.planned_waypoints.clear()
            self.map_widget.target_goal = None
            self.map_widget.update()
            if self.ws_thread:
                self.ws_thread.send_cmd({
                    "type": "nav_path",
                    "waypoints": self.map_widget.active_waypoints
                })
        else:
            self.map_widget.planned_waypoints.clear()
            self.map_widget.update()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())