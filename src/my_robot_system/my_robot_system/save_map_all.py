#!/usr/bin/env python3
import argparse
import math
import os
import sys
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
import subprocess

class MapSaver(Node):
    def __init__(self, prefix):
        super().__init__('custom_map_saver')
        self.prefix = prefix
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.cb, qos)
        self.saved = False

    def cb(self, msg):
        if self.saved:
            return
        self.saved = True
        prefix = self.prefix
        w, h = msg.info.width, msg.info.height
        data = np.array(msg.data, dtype=np.int8).reshape((h, w))

        pgm = np.full((h, w), 205, dtype=np.uint8)
        pgm[data == 0] = 254
        pgm[data == 100] = 0
        mask = (data > 0) & (data < 100)
        pgm[mask] = (254 * (100 - data[mask]) / 100).astype(np.uint8)
        pgm = np.flipud(pgm)

        os.makedirs(os.path.dirname(prefix), exist_ok=True)

        with open(f'{prefix}.pgm', 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode('ascii'))
            f.write(pgm.tobytes())

        q = msg.info.origin.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        with open(f'{prefix}.yaml', 'w') as f:
            f.write(f"image: {os.path.basename(prefix)}.pgm\n")
            f.write("mode: trinary\n")
            f.write(f"resolution: {msg.info.resolution:.5f}\n")
            f.write(f"origin: [{msg.info.origin.position.x:.4f}, {msg.info.origin.position.y:.4f}, {yaw:.4f}]\n")
            f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")

        cmd = [
            "ros2", "service", "call",
            "/slam_toolbox/serialize_map",
            "slam_toolbox/srv/SerializePoseGraph",
            f"{{filename: '{prefix}'}}"
        ]
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        
        self.get_logger().info(f"Map successfully saved to {prefix}.pgm and {prefix}.yaml")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('--dir', default='/home/radxa/Projects/robot_ws/maps')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    prefix = os.path.join(args.dir, args.name)

    rclpy.init()
    node = MapSaver(prefix)
    
    node.get_logger().info("Waiting for the /map topic to generate map files...")
    
    while rclpy.ok() and not node.saved:
        rclpy.spin_once(node, timeout_sec=0.5)
        
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()