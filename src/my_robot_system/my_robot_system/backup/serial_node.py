import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import Imu
from nmea_msgs.msg import Sentence
from geometry_msgs.msg import Twist

class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_node')

        # Konfiguracja portu (Zmień na odpowiedni ttyUSB / ttyACM jeśli trzeba)
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 230400)

        self.serial_port = self.get_parameter('port').value
        self.baud_rate = self.get_parameter('baudrate').value

        self.ser = None
        self.serial_buffer = ""

        # --- PUBLISHERS (Wysyłanie do ROS / EKF) ---
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 10)
        
        # Oficjalny typ wiadomości NMEA dla węzła nmea_navsat_driver
        self.pub_nmea = self.create_publisher(Sentence, '/nmea_sentence', 10) 

        # --- SUBSCRIBERS (Odbieranie z ROS) ---
        # Słuchamy komend jazdy od Twojego PathNavigator.py
        self.sub_cmd_vel = self.create_subscription(Twist, '/cmd_vel', self.cb_cmd_vel, 10)

        # Timer działający co 10 milisekund (100 Hz) - ultra szybkie czyszczenie kabla
        self.timer = self.create_timer(0.01, self.read_serial_data)

        self.connect_serial()

    def connect_serial(self):
        try:
            self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=0.01)
            self.ser.reset_input_buffer()
            self.serial_buffer = ""
            self.get_logger().info(f'Mostek uruchomiony. Połączono z ESP32 na {self.serial_port}')
        except Exception as e:
            self.get_logger().error(f'Brak ESP32 na porcie {self.serial_port}. Oczekuję na podłączenie...')

    def read_serial_data(self):
        # Automatyczne wznawianie połączenia, jeśli kabel "mrugnie"
        if self.ser is None or not self.ser.is_open:
            self.connect_serial()
            if self.ser is None or not self.ser.is_open:
                return

        try:
            bytes_waiting = self.ser.in_waiting
            if bytes_waiting > 0:
                # Wyssanie wszystkiego z kabla USB naraz
                chunk = self.ser.read(bytes_waiting).decode('utf-8', errors='ignore')
                self.serial_buffer += chunk

                if '\n' in self.serial_buffer:
                    lines = self.serial_buffer.split('\n')
                    
                    # Ostatni, zazwyczaj ucięty element, wraca do bufora na następny obieg
                    self.serial_buffer = lines.pop()

                    # Zmienna do filtra "Latest-only" dla IMU
                    latest_imu_line = None

                    for line in lines:
                        line = line.strip()
                        if not line:
                            continue

                        # 1. Filtr IMU (Odrzucanie opóźnień)
                        if line.startswith("IMU,"):
                            latest_imu_line = line

                        # 2. Błyskawiczny GPS (Zabezpiecza idealną synchronizację czasu dla filtra EKF)
                        elif line.startswith("$GN") or line.startswith("$GP"):
                            nmea_msg = Sentence()
                            nmea_msg.header.stamp = self.get_clock().now().to_msg()
                            nmea_msg.header.frame_id = "gps_link" # MUSI SIĘ ZGADZAĆ Z robot_launch.py!
                            nmea_msg.sentence = line
                            self.pub_nmea.publish(nmea_msg)

                    # --- PO PĘTLI: Tłumaczenie tylko najnowszej klatki z IMU ---
                    if latest_imu_line:
                        parts = latest_imu_line.split(',')
                        if len(parts) == 11:
                            imu_msg = Imu()
                            imu_msg.header.stamp = self.get_clock().now().to_msg()
                            imu_msg.header.frame_id = "imu_link" # MUSI SIĘ ZGADZAĆ Z robot_launch.py!
                            
                            imu_msg.linear_acceleration.x = float(parts[1])
                            imu_msg.linear_acceleration.y = float(parts[2])
                            imu_msg.linear_acceleration.z = float(parts[3])
                            
                            imu_msg.angular_velocity.x = float(parts[4])
                            imu_msg.angular_velocity.y = float(parts[5])
                            imu_msg.angular_velocity.z = float(parts[6])

                            imu_msg.orientation.w = float(parts[7])
                            imu_msg.orientation.x = float(parts[8])
                            imu_msg.orientation.y = float(parts[9])
                            imu_msg.orientation.z = float(parts[10])
                            
                            self.pub_imu.publish(imu_msg)

        except Exception as e:
            self.get_logger().warn(f'Przerwanie połączenia USB: {e}')
            try:
                self.ser.close()
            except:
                pass

    # --- Odbieranie prędkości z robota i wysyłanie fizycznie do ESP32 ---
    def cb_cmd_vel(self, msg):
        if self.ser and self.ser.is_open:
            # Parametr kinematyczny kosiarki (Rozstaw osi kół w metrach) 
            # UWAGA: Podmień '0.40' na fizyczny rozstaw od środka lewego do środka prawego koła!
            wheel_base = 0.40 
            
            # Przeliczenie z komendy ROS (jazda do przodu + obrót) na niezależne prędkości lewego i prawego koła
            vL = msg.linear.x - (msg.angular.z * wheel_base / 2.0)
            vR = msg.linear.x + (msg.angular.z * wheel_base / 2.0)

            # Zbudowanie komendy w formacie "M,vL,vR\n" zgodnym z ESP32
            cmd_str = f"M,{vL:.2f},{vR:.2f}\n"
            self.ser.write(cmd_str.encode('utf-8'))

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()