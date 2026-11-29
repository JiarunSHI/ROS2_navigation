"""Collect synchronized RGB and odometry trajectories in NoMaD format."""

from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import pickle
import re
import shutil
from typing import Deque, Optional, Tuple

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def _stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def _yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _angle_difference(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class TrajectoryCollector(Node):
    """Sample the camera stream without changing the camera driver's rate."""

    def __init__(self) -> None:
        super().__init__('nomad_trajectory_collector')

        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('odom_topic', '/odom_combined')
        self.declare_parameter('output_root', '~/nomad_data')
        self.declare_parameter('trajectory_name', '')
        self.declare_parameter('sample_rate', 4.0)
        self.declare_parameter('sync_tolerance', 0.05)
        self.declare_parameter('jpeg_quality', 85)
        self.declare_parameter('odom_history_size', 200)
        self.declare_parameter('record_map_pose', False)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('tf_timeout', 0.03)
        self.declare_parameter('max_translation_per_sample', 0.75)
        self.declare_parameter('max_rotation_per_sample', 1.5)
        self.declare_parameter('min_free_disk_gb', 5.0)
        self.declare_parameter('fsync_interval_frames', 20)

        self._image_topic = str(self.get_parameter('image_topic').value)
        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._sample_rate = float(self.get_parameter('sample_rate').value)
        self._sync_tolerance_ns = int(
            float(self.get_parameter('sync_tolerance').value) * 1_000_000_000
        )
        self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self._record_map_pose = bool(self.get_parameter('record_map_pose').value)
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._tf_timeout = float(self.get_parameter('tf_timeout').value)
        self._max_translation = float(
            self.get_parameter('max_translation_per_sample').value
        )
        self._max_rotation = float(self.get_parameter('max_rotation_per_sample').value)
        self._min_free_disk_bytes = int(
            float(self.get_parameter('min_free_disk_gb').value) * 1024 ** 3
        )
        self._fsync_interval = int(
            self.get_parameter('fsync_interval_frames').value
        )

        if self._sample_rate <= 0.0:
            raise ValueError('sample_rate must be greater than zero')
        if not 1 <= self._jpeg_quality <= 100:
            raise ValueError('jpeg_quality must be between 1 and 100')

        output_root = Path(
            os.path.expandvars(os.path.expanduser(
                str(self.get_parameter('output_root').value)
            ))
        )
        trajectory_name = str(self.get_parameter('trajectory_name').value).strip()
        if not trajectory_name:
            trajectory_name = datetime.now().strftime('traj_%Y%m%d_%H%M%S')
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', trajectory_name):
            raise ValueError(
                'trajectory_name may contain only letters, digits, dot, '
                'underscore and hyphen, and cannot be a path'
            )
        output_root.mkdir(parents=True, exist_ok=True)
        free_bytes = shutil.disk_usage(output_root).free
        if free_bytes < self._min_free_disk_bytes:
            raise RuntimeError(
                f'Insufficient free disk space under {output_root}: '
                f'{free_bytes / 1024 ** 3:.2f} GiB available, '
                f'{self._min_free_disk_bytes / 1024 ** 3:.2f} GiB required'
            )
        self._output_root = output_root
        self._trajectory_name = trajectory_name
        self._trajectory_dir = output_root / trajectory_name
        self._trajectory_dir.mkdir(parents=True, exist_ok=False)

        self._metadata_path = self._trajectory_dir / 'frames.jsonl'
        self._metadata_file = self._metadata_path.open('a', encoding='utf-8', buffering=1)
        self._bridge = CvBridge()
        self._latest_image: Optional[Image] = None
        self._odom_history: Deque[Tuple[int, Odometry]] = deque(
            maxlen=int(self.get_parameter('odom_history_size').value)
        )
        self._positions = []
        self._yaws = []
        self._last_image_stamp_ns = -1
        self._last_pose: Optional[Tuple[float, float, float]] = None
        self._last_pose_stamp_ns: Optional[int] = None
        self._recording = True
        self._finalized = False
        self._dropped_sync = 0
        self._dropped_conversion = 0
        self._image_size = None
        self._odom_frame = None

        self._tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Image, self._image_topic, self._on_image, sensor_qos)
        self.create_subscription(Odometry, self._odom_topic, self._on_odom, odom_qos)
        self.create_service(Trigger, '~/finalize', self._on_finalize)
        self.create_service(Trigger, '~/next_trajectory', self._on_next_trajectory)
        self._timer = self.create_timer(1.0 / self._sample_rate, self._sample_latest)

        self.get_logger().info(
            f'Collecting {self._image_topic} and {self._odom_topic} at '
            f'{self._sample_rate:.2f} Hz into {self._trajectory_dir}'
        )

    def _on_image(self, msg: Image) -> None:
        self._latest_image = msg

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_history.append((_stamp_ns(msg), msg))

    def _nearest_odom(self, stamp_ns: int) -> Optional[Tuple[int, Odometry]]:
        if not self._odom_history:
            return None
        nearest = min(self._odom_history, key=lambda item: abs(item[0] - stamp_ns))
        if abs(nearest[0] - stamp_ns) > self._sync_tolerance_ns:
            return None
        return nearest

    def _map_pose(self, image: Image) -> Optional[dict]:
        if not self._record_map_pose:
            return None
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._base_frame,
                Time.from_msg(image.header.stamp),
                timeout=Duration(seconds=self._tf_timeout),
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return {
            'frame_id': self._map_frame,
            'x': float(translation.x),
            'y': float(translation.y),
            'yaw': _yaw_from_quaternion(rotation),
        }

    def _sample_latest(self) -> None:
        if not self._recording or self._latest_image is None:
            return

        image = self._latest_image
        image_stamp_ns = _stamp_ns(image)
        if image_stamp_ns <= self._last_image_stamp_ns:
            return

        nearest = self._nearest_odom(image_stamp_ns)
        if nearest is None:
            self._dropped_sync += 1
            if self._dropped_sync % 20 == 1:
                self.get_logger().warning(
                    'No odometry sample within sync_tolerance; dropping RGB frame'
                )
            return

        odom_stamp_ns, odom = nearest
        position = odom.pose.pose.position
        yaw = _yaw_from_quaternion(odom.pose.pose.orientation)
        pose = (float(position.x), float(position.y), float(yaw))

        if self._last_pose is not None and self._last_pose_stamp_ns is not None:
            translation = math.hypot(
                pose[0] - self._last_pose[0], pose[1] - self._last_pose[1]
            )
            rotation = abs(_angle_difference(pose[2], self._last_pose[2]))
            nominal_period = 1.0 / self._sample_rate
            elapsed = max(
                (odom_stamp_ns - self._last_pose_stamp_ns) / 1_000_000_000.0,
                nominal_period,
            )
            gap_scale = elapsed / nominal_period
            translation_limit = self._max_translation * gap_scale
            rotation_limit = self._max_rotation * gap_scale
            if translation > translation_limit or rotation > rotation_limit:
                self.get_logger().error(
                    'Detected an odometry discontinuity '
                    f'(translation={translation:.3f}/{translation_limit:.3f} m, '
                    f'rotation={rotation:.3f}/{rotation_limit:.3f} rad over '
                    f'{elapsed:.3f} s). '
                    'Finalizing this trajectory before accepting more frames.'
                )
                self._recording = False
                self.finalize()
                return

        try:
            bgr = self._bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self._dropped_conversion += 1
            self.get_logger().error(f'Cannot convert RGB image: {exc}')
            return

        image_size = [int(bgr.shape[1]), int(bgr.shape[0])]
        if self._image_size is None:
            self._image_size = image_size
        elif image_size != self._image_size:
            self.get_logger().error(
                f'Image resolution changed from {self._image_size} to {image_size}; '
                'dropping the frame'
            )
            self._dropped_conversion += 1
            return

        index = len(self._positions)
        image_name = f'{index}.jpg'
        ok, encoded = cv2.imencode(
            '.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        )
        if not ok:
            self._dropped_conversion += 1
            self.get_logger().error('OpenCV failed to encode an RGB frame')
            return

        temporary_path = self._trajectory_dir / f'.{image_name}.tmp'
        final_path = self._trajectory_dir / image_name
        with temporary_path.open('wb') as image_file:
            image_file.write(encoded.tobytes())
        temporary_path.replace(final_path)

        metadata = {
            'index': index,
            'image': image_name,
            'image_stamp_ns': image_stamp_ns,
            'odom_stamp_ns': odom_stamp_ns,
            'sync_error_sec': abs(image_stamp_ns - odom_stamp_ns) / 1_000_000_000.0,
            'odom_pose': {
                'frame_id': odom.header.frame_id,
                'child_frame_id': odom.child_frame_id,
                'x': pose[0],
                'y': pose[1],
                'yaw': pose[2],
            },
            'map_pose': self._map_pose(image),
        }
        self._metadata_file.write(json.dumps(metadata, separators=(',', ':')) + '\n')
        self._odom_frame = odom.header.frame_id

        self._positions.append([pose[0], pose[1]])
        self._yaws.append(pose[2])
        self._last_pose = pose
        self._last_pose_stamp_ns = odom_stamp_ns
        self._last_image_stamp_ns = image_stamp_ns

        if self._fsync_interval > 0 and (index + 1) % self._fsync_interval == 0:
            self._metadata_file.flush()
            os.fsync(self._metadata_file.fileno())

        if index > 0 and index % 100 == 0:
            self.get_logger().info(f'Collected {index + 1} synchronized frames')

    def _on_finalize(self, _request: Trigger.Request, response: Trigger.Response):
        self._recording = False
        self.finalize()
        response.success = True
        response.message = f'Saved trajectory to {self._trajectory_dir}'
        return response

    def _next_trajectory_name(self) -> str:
        match = re.fullmatch(r'(.*?)(\d+)', self._trajectory_name)
        if match:
            prefix, number = match.groups()
            width = len(number)
            next_number = int(number) + 1
            while True:
                candidate = f'{prefix}{next_number:0{width}d}'
                if not (self._output_root / candidate).exists():
                    return candidate
                next_number += 1
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        candidate = f'{self._trajectory_name}_{timestamp}'
        suffix = 2
        while (self._output_root / candidate).exists():
            candidate = f'{self._trajectory_name}_{timestamp}_{suffix}'
            suffix += 1
        return candidate

    def _on_next_trajectory(
        self, _request: Trigger.Request, response: Trigger.Response
    ):
        if not self._positions:
            response.success = False
            response.message = 'Current trajectory has no synchronized frames'
            return response

        self._recording = False
        self.finalize()
        next_name = self._next_trajectory_name()
        free_bytes = shutil.disk_usage(self._output_root).free
        if free_bytes < self._min_free_disk_bytes:
            response.success = False
            response.message = (
                f'Current trajectory was saved, but only '
                f'{free_bytes / 1024 ** 3:.2f} GiB remains; no new trajectory started'
            )
            return response

        self._trajectory_name = next_name
        self._trajectory_dir = self._output_root / next_name
        self._trajectory_dir.mkdir(parents=False, exist_ok=False)
        self._metadata_path = self._trajectory_dir / 'frames.jsonl'
        self._metadata_file = self._metadata_path.open(
            'a', encoding='utf-8', buffering=1
        )
        self._positions = []
        self._yaws = []
        self._last_image_stamp_ns = -1
        self._last_pose = None
        self._last_pose_stamp_ns = None
        self._latest_image = None
        self._odom_history.clear()
        self._finalized = False
        self._dropped_sync = 0
        self._dropped_conversion = 0
        self._image_size = None
        self._odom_frame = None
        self._recording = True
        response.success = True
        response.message = f'Collecting new trajectory in {self._trajectory_dir}'
        self.get_logger().info(response.message)
        return response

    def finalize(self) -> None:
        if self._finalized:
            return
        self._finalized = True
        if not self._metadata_file.closed:
            self._metadata_file.flush()
            os.fsync(self._metadata_file.fileno())
            self._metadata_file.close()

        trajectory_data = {
            'position': np.asarray(self._positions, dtype=np.float32),
            'yaw': np.asarray(self._yaws, dtype=np.float32),
        }
        temporary_pickle = self._trajectory_dir / '.traj_data.pkl.tmp'
        with temporary_pickle.open('wb') as output:
            pickle.dump(trajectory_data, output, protocol=pickle.HIGHEST_PROTOCOL)
            output.flush()
            os.fsync(output.fileno())
        temporary_pickle.replace(self._trajectory_dir / 'traj_data.pkl')

        manifest = {
            'format': 'wheeltec_nomad_trajectory_v1',
            'sample_rate_hz': self._sample_rate,
            'image_topic': self._image_topic,
            'odom_topic': self._odom_topic,
            'frames': len(self._positions),
            'dropped_sync': self._dropped_sync,
            'dropped_conversion': self._dropped_conversion,
            'image_size': self._image_size,
            'odom_frame': self._odom_frame,
        }
        temporary_manifest = self._trajectory_dir / '.manifest.json.tmp'
        with temporary_manifest.open('w', encoding='utf-8') as manifest_file:
            manifest_file.write(json.dumps(manifest, indent=2) + '\n')
            manifest_file.flush()
            os.fsync(manifest_file.fileno())
        temporary_manifest.replace(self._trajectory_dir / 'manifest.json')
        self.get_logger().info(
            f'Finalized {len(self._positions)} frames in {self._trajectory_dir}'
        )

    def destroy_node(self):
        self.finalize()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryCollector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
