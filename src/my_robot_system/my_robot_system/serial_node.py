#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import serial
import threading
import time
import struct

from std_msgs.msg import Int8, Float32, Float32MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Image, Temperature, RelativeHumidity
from nav_msgs.msg import Odometry

MLX_HEADER = b'\xaa\x55'
MLX_ROWS = 24
MLX_COLS = 32
MLX_PIXELS = MLX_ROWS * MLX_COLS
MLX_FRAME_LEN = 2 + (MLX_PIXELS * 4) + 1

IMU_HEADER = b'\xaa\xa1'
IMU_FRAME_LEN = 2 + (10 * 4) + 1

ODOM_HEADER = b'\xaa\xa2'
ODOM_FRAME_LEN = 2 + (4 * 4) + 1

BME_HEADER = b'\xaa\xa3'
BME_FRAME_LEN = 2 + (4 * 4) + 1

BATTERY_HEADER = b'\xaa\xa4'
BATTERY_FRAME_LEN = 2 + (2 * 4) + 1

MAX_RX_BUFFER = 20000


class RobotHardwareBridge(Node):
    def __init__(self):
        super().__init__('robot_hardware_bridge')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 230400)
        self.declare_parameter('wheel_base_meters', 0.368)
        self.declare_parameter('wheel_radius_meters', 0.099)
        self.declare_parameter('odom_left_sign', -1.0)
        self.declare_parameter('odom_right_sign', -1.0)

        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = self.get_parameter('baud_rate').value
        self.wheel_base = self.get_parameter('wheel_base_meters').value
        self.wheel_radius = self.get_parameter('wheel_radius_meters').value
        self.odom_left_sign = self.get_parameter('odom_left_sign').value
        self.odom_right_sign = self.get_parameter('odom_right_sign').value

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.last_odom_time = None

        self.ser = None
        self.serial_lock = threading.Lock()

        self.connect_serial()

        self.sub_cmd_vel = self.create_subscription(Twist, '/rt/cmd_vel', self.cmd_vel_callback, 10)
        self.sub_mower = self.create_subscription(Int8, '/mower_status', self.mower_callback, 10)

        self.pub_imu = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odometry/wheel', 10)
        self.pub_thermal = self.create_publisher(Image, '/sensors/thermal_image', 10)

        self.pub_bme_temp = self.create_publisher(Temperature, '/sensors/temperature', 10)
        self.pub_bme_hum = self.create_publisher(RelativeHumidity, '/sensors/humidity', 10)
        self.pub_bme_gas = self.create_publisher(Float32, '/sensors/gas_resistance', 10)

        self.pub_battery = self.create_publisher(Float32MultiArray, '/sensors/battery', 10)

        self.read_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self.read_thread.start()

    def connect_serial(self):
        with self.serial_lock:
            try:
                if self.ser is not None:
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=1.0)
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
                self.get_logger().info(f'ESP32 connected on {self.serial_port}')
            except Exception as e:
                self.get_logger().error(f'Port error: {e}')
                self.ser = None

    def send_to_serial(self, data_str):
        with self.serial_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(data_str.encode('utf-8'))
                    self.ser.flush()
                except Exception:
                    pass

    def cmd_vel_callback(self, msg):
        v = msg.linear.x
        omega = msg.angular.z

        v_left = v - (omega * self.wheel_base / 2.0)
        v_right = v + (omega * self.wheel_base / 2.0)

        self.send_to_serial(f"M,{v_left:.3f},{v_right:.3f}\n")

    def mower_callback(self, msg):
        self.send_to_serial(f"BLDC,{msg.data}\n")

    def serial_read_loop(self):
        rx_buf = bytearray()
        while rclpy.ok():
            if self.ser is None or not self.ser.is_open:
                time.sleep(1.0)
                self.connect_serial()
                rx_buf.clear()
                continue

            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue

                rx_buf.extend(chunk)
                self.drain_rx_buffer(rx_buf)

                if len(rx_buf) > MAX_RX_BUFFER:
                    rx_buf.clear()

            except (serial.SerialException, OSError, AttributeError):
                self.get_logger().warn('Hardware Disconnect. Reconnecting...')
                rx_buf.clear()
                with self.serial_lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
            except Exception as e:
                self.get_logger().error(f'Serial loop error: {e}', throttle_duration_sec=5.0)

    def drain_rx_buffer(self, buf):
        while len(buf) >= 2:
            idx = buf.find(b'\xaa')
            if idx == -1:
                buf.clear()
                return
            if idx > 0:
                del buf[:idx]

            if len(buf) < 2:
                return

            header = bytes(buf[:2])

            if header == MLX_HEADER:
                frame_len = MLX_FRAME_LEN
                parser = self.parse_mlx
            elif header == IMU_HEADER:
                frame_len = IMU_FRAME_LEN
                parser = self.parse_imu
            elif header == ODOM_HEADER:
                frame_len = ODOM_FRAME_LEN
                parser = self.parse_odom
            elif header == BME_HEADER:
                frame_len = BME_FRAME_LEN
                parser = self.parse_bme
            elif header == BATTERY_HEADER:
                frame_len = BATTERY_FRAME_LEN
                parser = self.parse_battery
            else:
                del buf[:1]
                continue

            if len(buf) < frame_len:
                return

            frame = buf[:frame_len]

            calc_crc = 0
            for b in frame[:-1]:
                calc_crc ^= b

            if calc_crc == frame[-1]:
                parser(frame[2:-1])
                del buf[:frame_len]
            else:
                self.get_logger().warn(f'CRC error in frame {header.hex()}', throttle_duration_sec=2.0)
                del buf[:1]

    def parse_mlx(self, payload):
        img = Image()
        img.header.stamp = self.get_clock().now().to_msg()
        img.header.frame_id = 'thermal_link'
        img.height = MLX_ROWS
        img.width = MLX_COLS
        img.encoding = '32FC1'
        img.is_bigendian = 0
        img.step = MLX_COLS * 4
        img.data = bytes(payload)
        self.pub_thermal.publish(img)

    def parse_imu(self, payload):
        try:
            ax, ay, az, gx, gy, gz, w, x, y, z = struct.unpack('<10f', payload)
        except struct.error:
            return

        if not all(self.is_valid_float(v, 1000.0) for v in (ax, ay, az, gx, gy, gz, w, x, y, z)):
            return

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = 'imu_link'

        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az
        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz

        if w == 0.0 and x == 0.0 and y == 0.0 and z == 0.0:
            w = 1.0

        length = math.sqrt(w * w + x * x + y * y + z * z)
        if length == 0.0:
            length = 1.0

        imu.orientation.w = w / length
        imu.orientation.x = x / length
        imu.orientation.y = y / length
        imu.orientation.z = z / length

        for i in (0, 4, 8):
            imu.orientation_covariance[i] = 0.01
            imu.angular_velocity_covariance[i] = 0.05
            imu.linear_acceleration_covariance[i] = 0.1

        self.pub_imu.publish(imu)

    def parse_odom(self, payload):
        try:
            _, vel_l, _, vel_r = struct.unpack('<4f', payload)
        except struct.error:
            return

        vel_l *= self.odom_left_sign
        vel_r *= self.odom_right_sign

        if not (self.is_valid_float(vel_l, 50.0) and self.is_valid_float(vel_r, 50.0)):
            return

        self.process_odometry(vel_l, vel_r)

    def parse_bme(self, payload):
        try:
            temp_c, press_hpa, hum_pct, gas_index = struct.unpack('<4f', payload)
        except struct.error:
            return

        if not (self.in_range(temp_c, -40.0, 85.0) and
                self.in_range(hum_pct, 0.0, 100.0) and
                self.in_range(gas_index, 0.0, 100)):
            return

        self.publish_bme(temp_c, press_hpa, hum_pct, gas_index)

    def parse_battery(self, payload):
        try:
            voltage, percent = struct.unpack('<2f', payload)
        except struct.error:
            return

        if not (self.is_valid_float(voltage) and self.is_valid_float(percent)):
            return

        msg = Float32MultiArray()
        msg.data = [voltage, percent]
        self.pub_battery.publish(msg)

    def process_odometry(self, vel_l_rads, vel_r_rads):
        now = self.get_clock().now()

        if self.last_odom_time is None:
            self.last_odom_time = now
            return

        dt = (now.nanoseconds - self.last_odom_time.nanoseconds) / 1e9
        if dt <= 0.001:
            return

        self.last_odom_time = now

        v_left = vel_l_rads * self.wheel_radius
        v_right = vel_r_rads * self.wheel_radius

        v_linear = (v_right + v_left) / 2.0
        v_angular = (v_right - v_left) / self.wheel_base

        self.odom_yaw += v_angular * dt
        self.odom_x += v_linear * math.cos(self.odom_yaw) * dt
        self.odom_y += v_linear * math.sin(self.odom_yaw) * dt

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = math.sin(self.odom_yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.odom_yaw / 2.0)

        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular

        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[14] = 1e-9
        odom.pose.covariance[21] = 1e-9
        odom.pose.covariance[28] = 1e-9
        odom.pose.covariance[35] = 0.05

        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[7] = 1e-9
        odom.twist.covariance[14] = 1e-9
        odom.twist.covariance[21] = 1e-9
        odom.twist.covariance[28] = 1e-9
        odom.twist.covariance[35] = 0.05

        self.pub_odom.publish(odom)

    def publish_bme(self, temp_c, press_hpa, hum_pct, gas_index):
        stamp = self.get_clock().now().to_msg()

        t = Temperature()
        t.header.stamp = stamp
        t.header.frame_id = 'bme_link'
        t.temperature = temp_c
        t.variance = 0.0
        self.pub_bme_temp.publish(t)

        h = RelativeHumidity()
        h.header.stamp = stamp
        h.header.frame_id = 'bme_link'
        h.relative_humidity = hum_pct / 100.0
        h.variance = 0.0
        self.pub_bme_hum.publish(h)

        g = Float32()
        g.data = gas_index
        self.pub_bme_gas.publish(g)

    @staticmethod
    def is_finite(val):
        return not math.isnan(val) and not math.isinf(val)

    def is_valid_float(self, val, limit=100.0):
        return self.is_finite(val) and abs(val) < limit

    def in_range(self, val, lo, hi):
        return self.is_finite(val) and lo <= val <= hi


def main(args=None):
    rclpy.init(args=args)
    node = RobotHardwareBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
