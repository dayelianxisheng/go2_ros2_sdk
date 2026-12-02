#!/usr/bin/env python3
"""Restamp Go2 LiDAR clouds and odometry at receipt time, and publish odom TF.

The Go2 EDU sensor computer can boot without the workstation's wall-clock time.
The cloud and odometry are mutually synchronized, but their stamps may be minutes
behind ROS nodes on the workstation. Nav2 rejects such transforms as stale. This
bridge preserves every measurement and replaces only header.stamp with the local
receipt time.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster


class Go2SensorTimeBridge(Node):
    def __init__(self) -> None:
        super().__init__('go2_sensor_time_bridge')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._cloud_pub = self.create_publisher(
            PointCloud2, '/go2/utlidar/cloud', qos
        )
        self._cloud_base_pub = self.create_publisher(
            PointCloud2, '/go2/utlidar/cloud_base', qos
        )
        self._odom_pub = self.create_publisher(
            Odometry, '/go2/utlidar/robot_odom', qos
        )
        self._tf = TransformBroadcaster(self)
        self._reported_offset = False
        self._odom_origin = None
        self.create_subscription(PointCloud2, '/utlidar/cloud', self._on_cloud, qos)
        self.create_subscription(
            PointCloud2, '/utlidar/cloud_base', self._on_cloud_base, qos
        )
        self.create_subscription(Odometry, '/utlidar/robot_odom', self._on_odom, qos)
        self.get_logger().info(
            'Restamping LiDAR clouds and odometry at local receipt time'
        )

    def _on_cloud(self, msg: PointCloud2) -> None:
        now = self.get_clock().now()
        if not self._reported_offset:
            source_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            offset_s = (now.nanoseconds - source_ns) / 1_000_000_000.0
            self.get_logger().warning(
                f'Initial workstation-minus-sensor timestamp offset: {offset_s:.3f} s'
            )
            self._reported_offset = True
        msg.header.stamp = now.to_msg()
        self._cloud_pub.publish(msg)

    def _on_cloud_base(self, msg: PointCloud2) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        self._cloud_base_pub.publish(msg)

    def _on_odom(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        current_position = (position.x, position.y, position.z)
        current_orientation = self._normalize_quaternion(
            (orientation.x, orientation.y, orientation.z, orientation.w)
        )

        if self._odom_origin is None:
            self._odom_origin = (current_position, current_orientation)
            self.get_logger().info(
                'Rebasing odometry: the first received pose becomes (0, 0, 0)'
            )

        origin_position, origin_orientation = self._odom_origin
        origin_inverse = self._quaternion_inverse(origin_orientation)
        delta = tuple(
            current_position[index] - origin_position[index] for index in range(3)
        )
        relative_position = self._rotate_vector(origin_inverse, delta)
        relative_orientation = self._normalize_quaternion(
            self._quaternion_multiply(origin_inverse, current_orientation)
        )

        position.x, position.y, position.z = relative_position
        orientation.x, orientation.y, orientation.z, orientation.w = relative_orientation
        now_msg = self.get_clock().now().to_msg()
        msg.header.stamp = now_msg
        self._odom_pub.publish(msg)

        parent = msg.header.frame_id.strip()
        child = msg.child_frame_id.strip()
        if not parent or not child:
            self.get_logger().error('Ignoring odometry TF with an empty frame name')
            return
        tf = TransformStamped()
        tf.header = msg.header
        tf.child_frame_id = child
        tf.transform.translation.x = msg.pose.pose.position.x
        tf.transform.translation.y = msg.pose.pose.position.y
        tf.transform.translation.z = msg.pose.pose.position.z
        tf.transform.rotation = msg.pose.pose.orientation
        self._tf.sendTransform(tf)

    @staticmethod
    def _normalize_quaternion(quaternion):
        norm = math.sqrt(sum(component * component for component in quaternion))
        if norm < 1e-12:
            return (0.0, 0.0, 0.0, 1.0)
        return tuple(component / norm for component in quaternion)

    @staticmethod
    def _quaternion_inverse(quaternion):
        x, y, z, w = quaternion
        return (-x, -y, -z, w)

    @staticmethod
    def _quaternion_multiply(left, right):
        lx, ly, lz, lw = left
        rx, ry, rz, rw = right
        return (
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        )

    @classmethod
    def _rotate_vector(cls, quaternion, vector):
        vector_quaternion = (vector[0], vector[1], vector[2], 0.0)
        rotated = cls._quaternion_multiply(
            cls._quaternion_multiply(quaternion, vector_quaternion),
            cls._quaternion_inverse(quaternion),
        )
        return rotated[:3]


def main() -> None:
    rclpy.init()
    node = Go2SensorTimeBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
