#!/usr/bin/env python3
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Empty

import tf2_ros
from tf2_geometry_msgs import do_transform_pose_stamped


def _dist_xy(a: PoseStamped, b: PoseStamped) -> float:
    dx = a.pose.position.x - b.pose.position.x
    dy = a.pose.position.y - b.pose.position.y
    return math.hypot(dx, dy)


@dataclass
class SourceCfg:
    name: str
    odom_topic: str
    path_topic: str
    target_frame: str
    min_dt: float
    min_dist: float
    max_points: int
    queue_size: int


class OdomToPathNode(Node):
    def __init__(self) -> None:
        super().__init__('odom_to_path_node')

        # TF
        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ---- params (ROS2-compatible: arrays of scalars)
        self.declare_parameter('source_names', ['local'])                 # STRING_ARRAY
        self.declare_parameter('odom_topics', ['/odometry/local'])         # STRING_ARRAY
        self.declare_parameter('path_topics', ['/path/local'])             # STRING_ARRAY
        self.declare_parameter('target_frames', [''])                      # STRING_ARRAY

        self.declare_parameter('min_dt', [0.10])                           # DOUBLE_ARRAY
        self.declare_parameter('min_dist', [0.02])                         # DOUBLE_ARRAY

        self.declare_parameter('max_points', [3000])                       # INTEGER_ARRAY
        self.declare_parameter('queue_size', [50])                         # INTEGER_ARRAY

        names = self.get_parameter('source_names').value
        odom_topics = self.get_parameter('odom_topics').value
        path_topics = self.get_parameter('path_topics').value
        target_frames = self.get_parameter('target_frames').value
        min_dt = self.get_parameter('min_dt').value
        min_dist = self.get_parameter('min_dist').value
        max_points = self.get_parameter('max_points').value
        queue_size = self.get_parameter('queue_size').value

        if not isinstance(names, list) or len(names) == 0:
            self.get_logger().error("Parameter 'source_names' is empty. Check params YAML.")
            raise RuntimeError("Missing source_names")

        n = len(names)

        def _assert_len(arr, key):
            if not isinstance(arr, list) or len(arr) != n:
                self.get_logger().error(f"Parameter '{key}' must be a list with length {n}.")
                raise RuntimeError(f"Bad param length: {key}")

        _assert_len(odom_topics, 'odom_topics')
        _assert_len(path_topics, 'path_topics')

        # Optional arrays: if empty, fill defaults
        if not isinstance(target_frames, list) or len(target_frames) == 0:
            target_frames = [""] * n
        else:
            _assert_len(target_frames, 'target_frames')

        if not isinstance(min_dt, list) or len(min_dt) == 0:
            min_dt = [0.10] * n
        else:
            _assert_len(min_dt, 'min_dt')

        if not isinstance(min_dist, list) or len(min_dist) == 0:
            min_dist = [0.02] * n
        else:
            _assert_len(min_dist, 'min_dist')

        if not isinstance(max_points, list) or len(max_points) == 0:
            max_points = [3000] * n
        else:
            _assert_len(max_points, 'max_points')

        if not isinstance(queue_size, list) or len(queue_size) == 0:
            queue_size = [50] * n
        else:
            _assert_len(queue_size, 'queue_size')

        # internal stores
        self._sources: Dict[str, SourceCfg] = {}
        self._paths: Dict[str, Path] = {}
        self._last_pose: Dict[str, PoseStamped] = {}
        self._last_stamp: Dict[str, Time] = {}
        self._pubs: Dict[str, rclpy.publisher.Publisher] = {}
        self._subs = []

        for i in range(n):
            cfg = SourceCfg(
                name=str(names[i]),
                odom_topic=str(odom_topics[i]),
                path_topic=str(path_topics[i]),
                target_frame=str(target_frames[i]),
                min_dt=float(min_dt[i]),
                min_dist=float(min_dist[i]),
                max_points=int(max_points[i]),
                queue_size=int(queue_size[i]),
            )

            self._sources[cfg.name] = cfg
            self._paths[cfg.name] = Path()
            self._paths[cfg.name].header.frame_id = cfg.target_frame if cfg.target_frame else ""

            self._pubs[cfg.name] = self.create_publisher(Path, cfg.path_topic, 10)

            sub = self.create_subscription(
                Odometry,
                cfg.odom_topic,
                lambda msg, name=cfg.name: self._odom_cb(name, msg),
                cfg.queue_size,
            )
            self._subs.append(sub)

            self.get_logger().info(
                f"[{cfg.name}] {cfg.odom_topic} -> {cfg.path_topic}, "
                f"target_frame='{cfg.target_frame}', min_dt={cfg.min_dt}, min_dist={cfg.min_dist}, "
                f"max_points={cfg.max_points}"
            )

        self.create_service(Empty, 'reset_paths', self._reset_srv_cb)
        self.get_logger().info("Service: /reset_paths (std_srvs/Empty)")

    def _odom_cb(self, name: str, msg: Odometry) -> None:
        cfg = self._sources[name]

        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose

        if cfg.target_frame:
            try:
                tf = self._tf_buffer.lookup_transform(
                    cfg.target_frame,
                    ps.header.frame_id,
                    Time.from_msg(ps.header.stamp),
                    timeout=Duration(seconds=0.05),
                )
                ps = do_transform_pose_stamped(ps, tf)
            except Exception:
                return

        now_t = Time.from_msg(msg.header.stamp)

        if name in self._last_stamp:
            dt = (now_t - self._last_stamp[name]).nanoseconds * 1e-9
            if dt < cfg.min_dt:
                return

        if name in self._last_pose:
            if _dist_xy(ps, self._last_pose[name]) < cfg.min_dist:
                return

        self._last_stamp[name] = now_t
        self._last_pose[name] = ps

        path = self._paths[name]
        if not path.header.frame_id:
            path.header.frame_id = ps.header.frame_id

        path.header.stamp = self.get_clock().now().to_msg()
        path.poses.append(ps)

        if len(path.poses) > cfg.max_points:
            overflow = len(path.poses) - cfg.max_points
            path.poses = path.poses[overflow:]

        self._pubs[name].publish(path)

    def _reset_srv_cb(self, request, response):
        for k, cfg in self._sources.items():
            self._paths[k] = Path()
            self._paths[k].header.frame_id = cfg.target_frame if cfg.target_frame else ""
            self._last_pose.pop(k, None)
            self._last_stamp.pop(k, None)
        self.get_logger().warn("All paths reset.")
        return response


def main():
    rclpy.init()
    node = OdomToPathNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

