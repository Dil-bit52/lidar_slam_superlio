#!/usr/bin/env python3

import math
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
import yaml


class StaticMapPublisher(Node):

    def __init__(self):
        super().__init__('static_map_publisher')
        self.declare_parameter('yaml_filename', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('topic_name', '/map')

        yaml_filename = self.get_parameter('yaml_filename').value
        frame_id = self.get_parameter('frame_id').value
        topic_name = self.get_parameter('topic_name').value
        if not yaml_filename:
            raise RuntimeError('yaml_filename parameter is required')

        map_msg, map_path, image_path, counts = self.load_map(
            Path(yaml_filename), frame_id
        )
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(OccupancyGrid, topic_name, qos)
        self.publisher.publish(map_msg)

        origin = map_msg.info.origin
        self.get_logger().info(f'Loaded map YAML: {map_path}')
        self.get_logger().info(f'Loaded map image: {image_path}')
        self.get_logger().info(
            f'Published {map_msg.info.width}x{map_msg.info.height} map on '
            f'{topic_name} in {frame_id}, resolution={map_msg.info.resolution}, '
            f'origin=({origin.position.x}, {origin.position.y})'
        )
        self.get_logger().info(
            f'Cells: occupied={counts[100]}, unknown={counts[-1]}, free={counts[0]}'
        )

    def load_map(self, yaml_path, frame_id):
        yaml_path = yaml_path.expanduser().resolve()
        if not yaml_path.is_file():
            raise RuntimeError(f'Map YAML does not exist: {yaml_path}')

        with yaml_path.open('r', encoding='utf-8') as stream:
            metadata = yaml.safe_load(stream)
        if not isinstance(metadata, dict):
            raise RuntimeError(f'Invalid map YAML: {yaml_path}')

        image_name = metadata.get('image')
        resolution = float(metadata.get('resolution', 0.0))
        origin = metadata.get('origin')
        mode = metadata.get('mode', 'trinary')
        negate = int(metadata.get('negate', 0))
        occupied_thresh = float(metadata.get('occupied_thresh', 0.65))
        free_thresh = float(metadata.get('free_thresh', 0.196))
        if mode != 'trinary':
            raise RuntimeError('Only trinary map mode is supported')
        if negate not in (0, 1):
            raise RuntimeError('Map YAML negate must be 0 or 1')
        if not 0.0 <= free_thresh < occupied_thresh <= 1.0:
            raise RuntimeError(
                'Map YAML thresholds must satisfy '
                '0 <= free_thresh < occupied_thresh <= 1'
            )
        if not image_name or resolution <= 0.0:
            raise RuntimeError('Map YAML requires image and positive resolution')
        if not isinstance(origin, list) or len(origin) != 3:
            raise RuntimeError('Map YAML origin must be [x, y, yaw]')

        image_path = Path(image_name).expanduser()
        if not image_path.is_absolute():
            image_path = yaml_path.parent / image_path
        image_path = image_path.resolve()
        if not image_path.is_file():
            raise RuntimeError(f'Map image does not exist: {image_path}')

        with Image.open(image_path) as image:
            image = image.convert('L')
            width, height = image.size
            pixels = image.tobytes()

        def pixel_to_occupancy(value):
            occupancy = value / 255.0 if negate else (255 - value) / 255.0
            if occupancy > occupied_thresh:
                return 100
            if occupancy < free_thresh:
                return 0
            return -1

        data = []
        for row in range(height - 1, -1, -1):
            start = row * width
            data.extend(
                pixel_to_occupancy(value)
                for value in pixels[start:start + width]
            )

        stamp = self.get_clock().now().to_msg()
        map_msg = OccupancyGrid()
        map_msg.header.stamp = stamp
        map_msg.header.frame_id = frame_id
        map_msg.info.map_load_time = stamp
        map_msg.info.resolution = resolution
        map_msg.info.width = width
        map_msg.info.height = height
        map_msg.info.origin.position.x = float(origin[0])
        map_msg.info.origin.position.y = float(origin[1])
        map_msg.info.origin.position.z = 0.0
        yaw = float(origin[2])
        map_msg.info.origin.orientation.z = math.sin(yaw / 2.0)
        map_msg.info.origin.orientation.w = math.cos(yaw / 2.0)
        map_msg.data = data

        counts = {value: data.count(value) for value in (100, -1, 0)}
        return map_msg, yaml_path, image_path, counts


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StaticMapPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
