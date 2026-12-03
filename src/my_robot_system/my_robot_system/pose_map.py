#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PoseStamped


class PoseMapPublisher(Node):
    def __init__(self):
        super().__init__('pose_map')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('topic', '/pose_map')

        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        rate = self.get_parameter('rate_hz').value
        topic = self.get_parameter('topic').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(PoseStamped, topic, qos)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            'Publikuję %s -> %s na %s (%.1f Hz)'
            % (self.map_frame, self.base_frame, topic, rate))

    def tick(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time(seconds=0, nanoseconds=0))
        except TransformException as e:
            self.get_logger().warn(
                'Brak transformacji %s -> %s: %s'
                % (self.map_frame, self.base_frame, e),
                throttle_duration_sec=5.0)
            return

        msg = PoseStamped()
        msg.header = t.header  # frame_id = map, stamp z TF
        msg.pose.position.x = t.transform.translation.x
        msg.pose.position.y = t.transform.translation.y
        msg.pose.position.z = t.transform.translation.z
        msg.pose.orientation = t.transform.rotation
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PoseMapPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
