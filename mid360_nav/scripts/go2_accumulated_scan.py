#!/usr/bin/env python3
"""Build a denser 2D LaserScan from a short, odometry-compensated cloud window."""

from collections import deque
import math
from typing import Deque, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


Pose3D = Tuple[np.ndarray, np.ndarray]


def quaternion_to_rotation(x: float, y: float, z: float, w: float) -> np.ndarray:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def euler_to_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


class AccumulatedScan(Node):
    def __init__(self) -> None:
        super().__init__('go2_accumulated_scan')
        self.declare_parameter('accumulation_time', 0.8)
        self.declare_parameter('min_height', -0.20)
        self.declare_parameter('max_height', 1.50)
        self.declare_parameter('range_min', 0.45)
        self.declare_parameter('range_max', 15.0)
        self.declare_parameter('angle_increment', math.radians(0.5))
        self.declare_parameter('cloud_topic', '/go2/livox/lidar')
        self.declare_parameter('odom_topic', '/go2/utlidar/robot_odom')
        self.declare_parameter('sensor_x', 0.12)
        self.declare_parameter('sensor_y', 0.0)
        self.declare_parameter('sensor_z', 0.34)
        self.declare_parameter('sensor_roll', 0.0)
        self.declare_parameter('sensor_pitch', 0.0)
        self.declare_parameter('sensor_yaw', 0.0)

        self.window_s = float(self.get_parameter('accumulation_time').value)
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.angle_min = -math.pi
        self.angle_increment = float(self.get_parameter('angle_increment').value)
        self.bin_count = int(round(2.0 * math.pi / self.angle_increment))
        self.angle_max = self.angle_min + (self.bin_count - 1) * self.angle_increment
        self.cloud_topic = str(self.get_parameter('cloud_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.sensor_translation = np.array(
            [
                self.get_parameter('sensor_x').value,
                self.get_parameter('sensor_y').value,
                self.get_parameter('sensor_z').value,
            ],
            dtype=np.float64,
        )
        self.sensor_rotation = euler_to_rotation(
            float(self.get_parameter('sensor_roll').value),
            float(self.get_parameter('sensor_pitch').value),
            float(self.get_parameter('sensor_yaw').value),
        )

        self.pose: Optional[Pose3D] = None
        self.frames: Deque[Tuple[int, np.ndarray, Pose3D]] = deque()
        self.last_report_ns = 0

        self.publisher = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.odom_topic, self._on_odom, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2, self.cloud_topic, self._on_cloud, qos_profile_sensor_data
        )
        self.get_logger().info(
            f'accumulating {self.window_s:.2f}s of cloud data into '
            f'{self.bin_count} scan bins, range {self.range_min:.2f}-{self.range_max:.1f}m'
        )
        self.get_logger().info(
            f'cloud={self.cloud_topic}, sensor xyz={self.sensor_translation.tolist()}'
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        position = np.array([p.x, p.y, p.z], dtype=np.float64)
        rotation = quaternion_to_rotation(q.x, q.y, q.z, q.w)
        self.pose = (position, rotation)

    def _on_cloud(self, msg: PointCloud2) -> None:
        if self.pose is None:
            return

        raw = point_cloud2.read_points(
            msg, field_names=['x', 'y', 'z'], skip_nans=True
        )
        if isinstance(raw, np.ndarray) and raw.dtype.names:
            points = np.column_stack((raw['x'], raw['y'], raw['z'])).astype(
                np.float32, copy=False
            )
        else:
            points = np.asarray(list(raw), dtype=np.float32)

        if points.size == 0:
            return
        points = points.reshape((-1, 3))
        finite = np.isfinite(points).all(axis=1)
        points = points[finite]
        if points.size == 0:
            return

        # MID-360 sensor frame -> Go2 base_link. Parameters remain explicit so
        # a measured mount calibration can replace the initial tape-measure values.
        points = (
            points.astype(np.float64) @ self.sensor_rotation.T
            + self.sensor_translation
        ).astype(np.float32)

        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        current_pose = self.pose
        self.frames.append((stamp_ns, points, current_pose))
        cutoff_ns = stamp_ns - int(self.window_s * 1_000_000_000)
        while self.frames and self.frames[0][0] < cutoff_ns:
            self.frames.popleft()

        current_position, current_rotation = current_pose
        ranges = np.full(self.bin_count, np.inf, dtype=np.float32)

        for _, frame_points, (past_position, past_rotation) in self.frames:
            # Past base frame -> odom -> current base frame.
            world_points = frame_points.astype(np.float64) @ past_rotation.T + past_position
            local_points = (world_points - current_position) @ current_rotation
            local_x = local_points[:, 0]
            local_y = local_points[:, 1]

            distance = np.hypot(local_x, local_y)
            valid = (
                (local_points[:, 2] >= self.min_height)
                & (local_points[:, 2] <= self.max_height)
                & (distance >= self.range_min)
                & (distance <= self.range_max)
            )
            if not np.any(valid):
                continue
            angle = np.arctan2(local_y[valid], local_x[valid])
            bins = np.floor((angle - self.angle_min) / self.angle_increment).astype(np.int32)
            in_bins = (bins >= 0) & (bins < self.bin_count)
            np.minimum.at(ranges, bins[in_bins], distance[valid][in_bins])

        scan = LaserScan()
        scan.header = msg.header
        scan.header.frame_id = 'base_link'
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / 15.0
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges.tolist()
        self.publisher.publish(scan)

        if stamp_ns - self.last_report_ns >= 1_000_000_000:
            count = int(np.isfinite(ranges).sum())
            self.get_logger().info(
                f'window_frames={len(self.frames)} valid_bins={count}/{self.bin_count} '
                f'coverage={100.0 * count / self.bin_count:.1f}%'
            )
            self.last_report_ns = stamp_ns


def main() -> None:
    rclpy.init()
    node = AccumulatedScan()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
