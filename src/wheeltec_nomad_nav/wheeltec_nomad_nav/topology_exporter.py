"""Export optimized RTAB-Map graph poses, links and RGB node images."""

import json
import math
import os
from pathlib import Path

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
from rtabmap_msgs.srv import GetMap2, GetNodeData


def _yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _pose_2d(pose):
    return [
        float(pose.position.x),
        float(pose.position.y),
        _yaw_from_quaternion(pose.orientation),
    ]


class TopologyExporter(Node):
    """One-shot exporter for a completed RTAB-Map database."""

    def __init__(self) -> None:
        super().__init__('nomad_topology_exporter')
        self.declare_parameter('map_service', '/rtabmap/get_map_data2')
        self.declare_parameter('node_service', '/rtabmap/get_node_data')
        self.declare_parameter('output_dir', '~/nomad_topology')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('batch_size', 32)
        self.declare_parameter('jpeg_quality', 92)
        self.declare_parameter('service_timeout', 20.0)
        self.declare_parameter('overwrite', False)

        self._output_dir = Path(os.path.expandvars(os.path.expanduser(
            str(self.get_parameter('output_dir').value)
        )))
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._batch_size = int(self.get_parameter('batch_size').value)
        self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self._service_timeout = float(self.get_parameter('service_timeout').value)
        self._overwrite = bool(self.get_parameter('overwrite').value)
        if self._batch_size <= 0:
            raise ValueError('batch_size must be positive')
        if not 1 <= self._jpeg_quality <= 100:
            raise ValueError('jpeg_quality must be between 1 and 100')

        self._bridge = CvBridge()
        self._map_client = self.create_client(
            GetMap2, str(self.get_parameter('map_service').value)
        )
        self._node_client = self.create_client(
            GetNodeData, str(self.get_parameter('node_service').value)
        )

    def _wait_for_service(self, client, name: str) -> None:
        if not client.wait_for_service(timeout_sec=self._service_timeout):
            raise RuntimeError(f'RTAB-Map service is unavailable: {name}')

    def _call(self, client, request, name: str):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self._service_timeout
        )
        if not future.done():
            raise TimeoutError(f'Timed out waiting for {name}')
        exception = future.exception()
        if exception is not None:
            raise RuntimeError(f'{name} failed: {exception}')
        return future.result()

    def _decode_rgb(self, node):
        compressed = np.asarray(node.data.left_compressed, dtype=np.uint8)
        if compressed.size:
            image = cv2.imdecode(compressed, cv2.IMREAD_COLOR)
            if image is not None:
                return image
        if node.data.left.height and node.data.left.width:
            try:
                return self._bridge.imgmsg_to_cv2(
                    node.data.left, desired_encoding='bgr8'
                )
            except CvBridgeError as exc:
                self.get_logger().warning(
                    f'Cannot decode raw RGB for node {node.id}: {exc}'
                )
        return None

    def export(self) -> Path:
        topology_path = self._output_dir / 'topology.json'
        if topology_path.exists() and not self._overwrite:
            raise FileExistsError(
                f'{topology_path} already exists; set overwrite:=true to replace it'
            )
        image_dir = self._output_dir / 'images'
        image_dir.mkdir(parents=True, exist_ok=True)

        map_service = str(self.get_parameter('map_service').value)
        node_service = str(self.get_parameter('node_service').value)
        self._wait_for_service(self._map_client, map_service)
        self._wait_for_service(self._node_client, node_service)

        request = GetMap2.Request()
        request.global_map = True
        request.optimized = True
        request.with_images = False
        request.with_scans = False
        request.with_user_data = False
        request.with_grids = False
        request.with_words = False
        request.with_global_descriptors = False
        response = self._call(self._map_client, request, map_service)
        graph = response.data.graph
        if len(graph.poses_id) != len(graph.poses):
            raise RuntimeError('RTAB-Map returned mismatched pose IDs and poses')

        optimized_poses = {
            int(node_id): pose
            for node_id, pose in zip(graph.poses_id, graph.poses)
            if int(node_id) > 0
        }
        if not optimized_poses:
            raise RuntimeError('RTAB-Map graph contains no positive node IDs')

        exported_nodes = []
        node_ids = sorted(optimized_poses)
        for offset in range(0, len(node_ids), self._batch_size):
            batch = node_ids[offset:offset + self._batch_size]
            node_request = GetNodeData.Request()
            node_request.ids = batch
            node_request.images = True
            node_request.scan = False
            node_request.grid = False
            node_request.user_data = False
            node_response = self._call(
                self._node_client, node_request, node_service
            )
            for node in node_response.data:
                node_id = int(node.id)
                if node_id not in optimized_poses:
                    continue
                image = self._decode_rgb(node)
                if image is None:
                    self.get_logger().warning(
                        f'Node {node_id} has no decodable RGB image; skipping it'
                    )
                    continue
                image_name = f'{node_id}.jpg'
                image_path = image_dir / image_name
                ok = cv2.imwrite(
                    str(image_path), image,
                    [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality],
                )
                if not ok:
                    raise RuntimeError(f'Cannot write topology image {image_path}')
                exported_nodes.append({
                    'id': node_id,
                    'map_id': int(node.map_id),
                    'stamp': float(node.stamp),
                    'label': str(node.label),
                    'pose': _pose_2d(optimized_poses[node_id]),
                    'odom_pose': _pose_2d(node.pose),
                    'image': f'images/{image_name}',
                })

        exported_ids = {node['id'] for node in exported_nodes}
        links = [
            {
                'from': int(link.from_id),
                'to': int(link.to_id),
                'type': int(link.type),
            }
            for link in graph.links
            if int(link.from_id) in exported_ids and int(link.to_id) in exported_ids
        ]
        result = {
            'format': 'wheeltec_rtabmap_rgb_topology_v1',
            'frame_id': self._map_frame,
            'nodes': sorted(exported_nodes, key=lambda node: node['id']),
            'links': links,
        }
        temporary_path = self._output_dir / '.topology.json.tmp'
        temporary_path.write_text(
            json.dumps(result, indent=2) + '\n', encoding='utf-8'
        )
        temporary_path.replace(topology_path)
        self.get_logger().info(
            f'Exported {len(exported_nodes)} RGB nodes and {len(links)} links '
            f'to {topology_path}'
        )
        return topology_path


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TopologyExporter()
    try:
        node.export()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
