import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped, PointStamped
from sensor_msgs.msg import CompressedImage, Temperature, RelativeHumidity, FluidPressure
from std_msgs.msg import Bool, Float32, Float32MultiArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from nav2_msgs.action import NavigateToPose, FollowWaypoints
from collections import deque

import atexit
import threading
import asyncio
import json
import math
import subprocess
import os
import signal
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, Form, HTTPException
from fastapi.responses import StreamingResponse, FileResponse
from fastapi.middleware.cors import CORSMiddleware
import uvicorn

active_processes = {
    "slam": None,
    "localization": None,
    "nav2": None
}


class DashboardBridgeNode(Node):
    def __init__(self):
        super().__init__('dashboard_bridge_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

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

        self.pose_history = deque(maxlen=100)

        self.sub_cam = self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.camera_callback, qos_video)
        self.latest_frame = b''

        self.sub_pose = self.create_subscription(PoseStamped, '/pose_map', self.pose_callback, qos)
        self.robot_pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}

        self.sub_temp = self.create_subscription(Temperature, '/sensors/temperature', self.temp_callback, 10)
        self.sub_hum = self.create_subscription(RelativeHumidity, '/sensors/humidity', self.hum_callback, 10)
        self.sub_press = self.create_subscription(FluidPressure, '/sensors/pressure', self.press_callback, 10)
        self.sub_gas = self.create_subscription(Float32, '/sensors/gas_resistance', self.gas_callback, 10)

        self.sub_battery = self.create_subscription(Float32MultiArray, '/sensors/battery', self.battery_callback, 10)

        self.bme_data = {
            "temperature": 0.0,
            "humidity": 0.0,
            "pressure": 0.0,
            "iaq": 0.0
        }

        self.battery_data = {
            "voltage": 0.0,
            "percent": 0.0
        }

        self.inspection_active = False
        self.pub_inspection_active = self.create_publisher(Bool, '/inspection/active', qos_state)
        self.set_inspection_active(False)

        self.sub_hotspot = self.create_subscription(PointStamped, '/inspection/hotspot_localization', self.hotspot_callback, 10)
        self.new_hotspots = []
        self.hotspot_lock = threading.Lock()

        self.sub_person = self.create_subscription(PointStamped, '/inspection/person_localization', self.person_callback, 10)
        self.new_persons = []
        self.person_lock = threading.Lock()

        self.pub_cmd_vel = self.create_publisher(Twist, 'rt/cmd_vel', 10)
        self.pub_estop = self.create_publisher(Bool, 'rt/robot_status', 10)
        self.pub_goal = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.pub_path = self.create_publisher(Path, '/planned_path', 10)

        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.follow_waypoints_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self.current_goal_handle = None

    def set_inspection_active(self, active):
        self.inspection_active = bool(active)
        msg = Bool()
        msg.data = self.inspection_active
        self.pub_inspection_active.publish(msg)

    def camera_callback(self, msg):
        self.latest_frame = bytes(msg.data)

    def pose_callback(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose_history.append((t, self.robot_pose["x"], self.robot_pose["y"], self.robot_pose["yaw"]))

        q = msg.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.robot_pose = {
            "x": float(msg.pose.position.x),
            "y": float(msg.pose.position.y),
            "yaw": float(yaw)
        }

    def temp_callback(self, msg):
        self.bme_data["temperature"] = msg.temperature

    def hum_callback(self, msg):
        self.bme_data["humidity"] = msg.relative_humidity

    def press_callback(self, msg):
        self.bme_data["pressure"] = msg.fluid_pressure

    def gas_callback(self, msg):
        self.bme_data["iaq"] = msg.data

    def battery_callback(self, msg):
        if len(msg.data) >= 2:
            self.battery_data["voltage"] = msg.data[0]
            self.battery_data["percent"] = msg.data[1]

    def hotspot_callback(self, msg):
        if not self.inspection_active:
            return
        with self.hotspot_lock:
            self.new_hotspots.append({
                "x": self.robot_pose["x"],
                "y": self.robot_pose["y"],
                "timestamp": msg.header.stamp.sec
            })

    def person_callback(self, msg):
        if not self.inspection_active:
            return
        target_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.pose_history:
            _, rx, ry, yaw = min(self.pose_history, key=lambda p: abs(p[0] - target_t))
        else:
            rx = self.robot_pose["x"]
            ry = self.robot_pose["y"]
            yaw = self.robot_pose["yaw"]
        lx = float(msg.point.x)
        ly = float(msg.point.y)
        map_x = rx + lx * math.cos(yaw) - ly * math.sin(yaw)
        map_y = ry + lx * math.sin(yaw) + ly * math.cos(yaw)
        with self.person_lock:
            self.new_persons.append({
                "x": map_x,
                "y": map_y,
                "timestamp": msg.header.stamp.sec
            })
            

    def _goal_response_callback(self, future):
        try:
            goal_handle = future.result()
            if goal_handle.accepted:
                self.current_goal_handle = goal_handle
        except Exception:
            pass

    def cancel_nav(self):
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.current_goal_handle = None

    def send_cmd_vel(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.pub_cmd_vel.publish(msg)

    def send_nav_goal(self, x, y):
        self.cancel_nav()
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.0
        msg.pose.orientation.w = 1.0
        self.pub_goal.publish(msg)

        if self.nav_to_pose_client.wait_for_server(timeout_sec=0.5):
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose = msg
            future = self.nav_to_pose_client.send_goal_async(goal_msg)
            future.add_done_callback(self._goal_response_callback)

    def send_nav_path(self, waypoints_list):
        self.cancel_nav()
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"

        poses = []
        for i, wp in enumerate(waypoints_list):
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(wp["x"])
            pose.pose.position.y = float(wp["y"])
            pose.pose.position.z = 0.0

            if i + 1 < len(waypoints_list):
                dx = float(waypoints_list[i + 1]["x"]) - float(wp["x"])
                dy = float(waypoints_list[i + 1]["y"]) - float(wp["y"])
                yaw = math.atan2(dy, dx)
                pose.pose.orientation.z = math.sin(yaw / 2.0)
                pose.pose.orientation.w = math.cos(yaw / 2.0)
            else:
                pose.pose.orientation.w = 1.0

            msg.poses.append(pose)
            poses.append(pose)

        self.pub_path.publish(msg)

        if poses and self.follow_waypoints_client.wait_for_server(timeout_sec=0.5):
            goal_msg = FollowWaypoints.Goal()
            goal_msg.poses = poses
            future = self.follow_waypoints_client.send_goal_async(goal_msg)
            future.add_done_callback(self._goal_response_callback)


app = FastAPI()
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])
ros_node = None


async def video_generator():
    last_sent = None
    while True:
        if ros_node and ros_node.latest_frame and ros_node.latest_frame is not last_sent:
            last_sent = ros_node.latest_frame
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + last_sent + b'\r\n')
        await asyncio.sleep(0.1)


@app.get("/camera/stream")
async def video_stream():
    return StreamingResponse(video_generator(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/latest_anomaly_image")
async def get_latest_anomaly():
    file_path = "/home/radxa/Projects/robot_ws/latest_anomaly.jpg"
    if os.path.exists(file_path):
        return FileResponse(file_path)
    return {"error": "No hotspot photo"}


@app.get("/api/latest_person_image")
async def get_latest_person():
    file_path = "/home/radxa/Projects/robot_ws/latest_person.jpg"
    if os.path.exists(file_path):
        return FileResponse(file_path)
    return {"error": "No person photo"}


@app.post("/api/map/save")
async def save_map(name: str = Form(...)):
    cmd = f"source /home/radxa/Projects/robot_ws/install/setup.bash && python3 /home/radxa/Projects/robot_ws/src/my_robot_system/my_robot_system/save_map_all.py {name}"
    proc = subprocess.run(["/bin/bash", "-c", cmd], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if proc.returncode != 0:
        raise HTTPException(status_code=500, detail="Error saving map")
    return {"status": "ok"}


@app.get("/api/map/file/{name}/{ext}")
async def get_map_file(name: str, ext: str):
    file_path = f"/home/radxa/Projects/robot_ws/maps/{name}.{ext}"
    if os.path.exists(file_path):
        return FileResponse(file_path)
    raise HTTPException(status_code=404, detail="File not found")


def stop_process_group(key):
    proc = active_processes.get(key)
    if proc and proc.poll() is None:
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGINT)
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(pgid, signal.SIGKILL)
            proc.wait()
        except ProcessLookupError:
            pass
    active_processes[key] = None


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()

    async def send_telemetry():
        while True:
            if ros_node:
                current_hotspots = []
                with ros_node.hotspot_lock:
                    if ros_node.new_hotspots:
                        current_hotspots = ros_node.new_hotspots.copy()
                        ros_node.new_hotspots.clear()

                current_persons = []
                with ros_node.person_lock:
                    if ros_node.new_persons:
                        current_persons = ros_node.new_persons.copy()
                        ros_node.new_persons.clear()

                data = {
                    "type": "telemetry",
                    "pose": ros_node.robot_pose,
                    "sensors": {
                        "temperature": ros_node.bme_data["temperature"],
                        "humidity": ros_node.bme_data["humidity"],
                        "pressure": ros_node.bme_data["pressure"],
                        "iaq": ros_node.bme_data["iaq"],
                        "battery_v": ros_node.battery_data["voltage"],
                        "battery_pct": ros_node.battery_data["percent"]
                    },
                    "hotspots": current_hotspots,
                    "persons": current_persons
                }

                try:
                    payload = json.dumps(data)
                    await websocket.send_text(payload)
                except Exception:
                    break
            await asyncio.sleep(0.1)

    telemetry_task = asyncio.ensure_future(send_telemetry())

    try:
        while True:
            data = await websocket.receive_text()
            payload = json.loads(data)

            if payload.get("type") == "cmd_vel":
                ros_node.cancel_nav()
                ros_node.send_cmd_vel(payload["linear_x"], payload["angular_z"])
            elif payload.get("type") == "estop":
                ros_node.cancel_nav()
                ros_node.send_cmd_vel(0.0, 0.0)
            elif payload.get("type") == "nav_goal":
                ros_node.send_nav_goal(payload["x"], payload["y"])
            elif payload.get("type") == "nav_path":
                ros_node.send_nav_path(payload["waypoints"])
            elif payload.get("type") == "launch":
                task = payload.get("task")
                action = payload.get("action")

                if action == "start":
                    if task == "slam":
                        ros_node.set_inspection_active(False)
                        if active_processes.get("slam") is None or active_processes["slam"].poll() is not None:
                            cmd = "source /home/radxa/Projects/robot_ws/install/setup.bash && exec ros2 launch slam_toolbox online_async_launch.py"
                            active_processes["slam"] = subprocess.Popen(
                                ["/bin/bash", "-c", cmd],
                                preexec_fn=os.setsid
                            )
                    elif task == "localization":
                        map_name = payload.get("map_name", "map")
                        if active_processes.get("localization") is None or active_processes["localization"].poll() is not None:
                            cmd_loc = f"source /home/radxa/Projects/robot_ws/install/setup.bash && exec ros2 launch my_robot_system localization_launch_mod.py map_path:=/home/radxa/Projects/robot_ws/maps/{map_name}"
                            active_processes["localization"] = subprocess.Popen(
                                ["/bin/bash", "-c", cmd_loc],
                                preexec_fn=os.setsid
                            )
                        if active_processes.get("nav2") is None or active_processes["nav2"].poll() is not None:
                            cmd_nav = "source /home/radxa/Projects/robot_ws/install/setup.bash && sleep 3 && exec ros2 launch my_robot_system nav2_custom_launch.py"
                            active_processes["nav2"] = subprocess.Popen(
                                ["/bin/bash", "-c", cmd_nav],
                                preexec_fn=os.setsid
                            )
                        ros_node.set_inspection_active(True)

                elif action == "stop":
                    if task == "slam":
                        stop_process_group("slam")
                        subprocess.run(["pkill", "-9", "-f", "slam_toolbox"], stderr=subprocess.DEVNULL)
                    elif task == "localization":
                        ros_node.set_inspection_active(False)
                        stop_process_group("nav2")
                        stop_process_group("localization")
                        subprocess.run(["pkill", "-9", "-f", "controller_server|planner_server|behavior_server|bt_navigator|waypoint_follower|lifecycle_manager"], stderr=subprocess.DEVNULL)
                        subprocess.run(["pkill", "-9", "-f", "slam_toolbox"], stderr=subprocess.DEVNULL)

    except WebSocketDisconnect:
        pass
    finally:
        telemetry_task.cancel()


def ros_spin_thread():
    rclpy.init()
    global ros_node
    ros_node = DashboardBridgeNode()
    rclpy.spin(ros_node)


def cleanup_all_processes():
    if ros_node is not None:
        ros_node.set_inspection_active(False)
    for key in list(active_processes.keys()):
        stop_process_group(key)
    subprocess.run(
        ["pkill", "-9", "-f", "controller_server|planner_server|behavior_server|bt_navigator|waypoint_follower|lifecycle_manager|slam_toolbox"],
        stderr=subprocess.DEVNULL
    )
    if rclpy.ok():
        rclpy.shutdown()


atexit.register(cleanup_all_processes)


def main():
    threading.Thread(target=ros_spin_thread, daemon=True).start()
    try:
        uvicorn.run(app, host="0.0.0.0", port=8000)
    except KeyboardInterrupt:
        pass
    finally:
        cleanup_all_processes()
        os._exit(0)


if __name__ == "__main__":
    main()