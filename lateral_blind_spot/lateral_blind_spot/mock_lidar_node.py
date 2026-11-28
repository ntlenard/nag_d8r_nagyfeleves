#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class MockLidarNode(Node):
    def __init__(self):
        super().__init__("mock_lidar_node")
        self.pub = self.create_publisher(LaserScan, "/scan", 10)
        self.timer = self.create_timer(0.1, self.publish_scan)
        self.t = 0.0
        self.get_logger().info("Mock 2D LiDAR started on /scan")

    def publish_scan(self):
        self.t += 0.1
        num_beams = 360
        angle_min = -math.pi
        angle_max = math.pi
        angle_increment = (angle_max - angle_min) / num_beams

        left_dist = 0.35 + 0.85 * (0.5 + 0.5 * math.sin(self.t * 0.8))
        right_dist = 0.35 + 0.85 * (0.5 + 0.5 * math.cos(self.t * 0.8))

        ranges = []
        for i in range(num_beams):
            angle = angle_min + i * angle_increment
            deg = math.degrees(angle)
            if 45.0 <= deg <= 135.0:
                ranges.append(left_dist)
            elif -135.0 <= deg <= -45.0:
                ranges.append(right_dist)
            else:
                ranges.append(3.5)

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "laser"
        msg.angle_min = angle_min
        msg.angle_max = angle_max
        msg.angle_increment = angle_increment
        msg.range_min = 0.05
        msg.range_max = 12.0
        msg.ranges = ranges
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockLidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
