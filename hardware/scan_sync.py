
import rclpy
import time

from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from collections import deque


class ScanSync(Node):

    def __init__(self):
        super().__init__('scan_sync')

        self.buffer = Buffer()
        self.listener = TransformListener(
            self.buffer, self
        )

        self.queue = deque(maxlen=30)

        self.publisher = self.create_publisher(
            LaserScan, '/scan_sync', 10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.01, self.process_queue
        )

        self.get_logger().info(
            'LiDAR synchronization started'
        )

    def scan_callback(self, msg):
        self.queue.append((time.monotonic(), msg))

    def process_queue(self):

        while self.queue:

            received, msg = self.queue[0]

            stamp = Time.from_msg(msg.header.stamp)

            end_stamp = stamp + Duration(
                seconds=max(0.0, msg.time_increment * len(msg.ranges))
            )

            start_ok = self.buffer.can_transform(
                'odom', msg.header.frame_id, stamp
            )

            end_ok = self.buffer.can_transform(
                'odom', msg.header.frame_id, end_stamp
            )

            if start_ok and end_ok:
                self.publisher.publish(msg)
                self.queue.popleft()

            elif time.monotonic() - received > 1.0:
                self.queue.popleft()
                self.get_logger().warn(
                    'Scan dropped: TF unavailable'
                )

            else:
                break


def main():
    rclpy.init()
    node = ScanSync()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
