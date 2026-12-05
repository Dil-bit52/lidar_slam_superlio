#!/usr/bin/env python3

import os
import sys
import argparse

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
import yaml
from PIL import Image
import numpy as np


class MapSaver:

    def __init__(self, save_path):
        self.save_path = save_path
        self.map_msg = None
        self.sub = None

    def cb(self, msg):
        self.map_msg = msg

    def run(self):
        rclpy.init()
        node = rclpy.create_node('map_saver_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.sub = node.create_subscription(OccupancyGrid, '/map', self.cb, qos)

        # also print topic info for debugging
        topic_info = node.get_publishers_info_by_topic('/map')
        if topic_info:
            node.get_logger().info(f'Found {len(topic_info)} publisher(s) on /map')
        else:
            node.get_logger().warn('No publishers found on /map topic!')

        node.get_logger().info('Waiting for /map message ...')
        max_wait = 30  # seconds
        elapsed = 0
        while rclpy.ok() and self.map_msg is None and elapsed < max_wait:
            rclpy.spin_once(node, timeout_sec=0.1)
            elapsed += 0.1
            if int(elapsed) % 5 == 0 and elapsed - int(elapsed) < 0.1:
                node.get_logger().info(f'  ... still waiting ({int(elapsed)}s)')

        if self.map_msg is None:
            node.get_logger().error(f'Failed to receive /map after {max_wait}s')
            node.get_logger().warn('Check: (1) Is slam_toolbox running? (2) ros2 topic list | grep map')
            node.destroy_node()
            rclpy.shutdown()
            return 1

        msg = self.map_msg
        node.get_logger().info(f'Received map: {msg.info.width}x{msg.info.height}, '
                               f'resolution={msg.info.resolution}')

        # convert occupancy grid to PGM image
        width = msg.info.width
        height = msg.info.height
        data = np.array(msg.data, dtype=np.int8).reshape((height, width))

        # nav_msgs/OccupancyGrid: -1=unknown, 0=free, 100=occupied
        # PGM: 0=black(occupied), 205=gray(unknown), 255=white(free)
        img_data = np.full((height, width), 205, dtype=np.uint8)  # default unknown
        img_data[data == 0] = 255    # free -> white
        img_data[data == 100] = 0    # occupied -> black
        img_data[data == -1] = 205   # unknown -> gray

        # flip vertically (OccupancyGrid origin is bottom-left, image origin is top-left)
        img_data = np.flipud(img_data)

        img = Image.fromarray(img_data, mode='L')
        os.makedirs(os.path.dirname(os.path.abspath(self.save_path)), exist_ok=True)
        pgm_path = self.save_path + '.pgm'
        img.save(pgm_path)
        node.get_logger().info(f'Saved PGM: {pgm_path}')

        # save YAML sidecar
        yaml_path = self.save_path + '.yaml'
        yaml_data = {
            'image': os.path.basename(pgm_path),
            'mode': 'trinary',
            'resolution': msg.info.resolution,
            'origin': [msg.info.origin.position.x,
                       msg.info.origin.position.y,
                       0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25,
        }
        with open(yaml_path, 'w') as f:
            yaml.dump(yaml_data, f, default_flow_style=False)
        node.get_logger().info(f'Saved YAML: {yaml_path}')

        node.destroy_node()
        rclpy.shutdown()
        return 0


def main():
    parser = argparse.ArgumentParser(description='Save /map (OccupancyGrid) to PGM+YAML')
    package_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser.add_argument('-f', '--file', default=os.path.join(package_dir, 'map', '2d_grid'),
                        help='Output file prefix (without extension)')
    args = parser.parse_args()

    saver = MapSaver(args.file)
    rc = saver.run()
    sys.exit(rc)


if __name__ == '__main__':
    main()
