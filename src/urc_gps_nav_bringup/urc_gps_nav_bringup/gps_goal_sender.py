#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.duration import Duration

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

from tf2_ros import Buffer, TransformListener

# fallback용(pyproj가 없을 때)
from geographiclib.geodesic import Geodesic

try:
    from pyproj import Transformer
    _HAS_PYPROJ = True
except Exception:
    _HAS_PYPROJ = False


def yaw_to_quat(yaw_rad: float):
    half = yaw_rad * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def utm_zone_from_lon(lon_deg: float) -> int:
    # 1..60
    return int((lon_deg + 180.0) // 6.0) + 1


def epsg_utm(zone: int, lat_deg: float) -> int:
    # 북반구 326xx, 남반구 327xx
    return (32600 + zone) if lat_deg >= 0.0 else (32700 + zone)


class GpsGoalSender(Node):
    def __init__(self):
        super().__init__('gps_goal_sender')

        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('navigate_action', 'navigate_to_pose')

        self.declare_parameter('datum_lat', 0.0)
        self.declare_parameter('datum_lon', 0.0)
        self.declare_parameter('goal_lat', 0.0)
        self.declare_parameter('goal_lon', 0.0)

        # ENU yaw: 0deg=+x(East), 90deg=+y(North)
        self.declare_parameter('goal_yaw_deg', 0.0)

        # 옵션: UTM zone 강제(0이면 datum_lon으로 자동)
        self.declare_parameter('utm_zone', 0)

        # 옵션: TF 준비될 때까지 기다릴지
        self.declare_parameter('wait_for_tf', True)

        # 액션 서버 대기(반복 타이머에서 계속 체크)
        self.declare_parameter('action_wait_timeout_sec', 0.2)

        self.frame_id = str(self.get_parameter('frame_id').value)
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self.action_name = str(self.get_parameter('navigate_action').value)

        self.datum_lat = float(self.get_parameter('datum_lat').value)
        self.datum_lon = float(self.get_parameter('datum_lon').value)
        self.goal_lat = float(self.get_parameter('goal_lat').value)
        self.goal_lon = float(self.get_parameter('goal_lon').value)
        self.goal_yaw_deg = float(self.get_parameter('goal_yaw_deg').value)

        self.utm_zone = int(self.get_parameter('utm_zone').value)
        self.wait_for_tf = bool(self.get_parameter('wait_for_tf').value)
        self.action_wait_timeout_sec = float(self.get_parameter('action_wait_timeout_sec').value)

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Action client
        self._ac = ActionClient(self, NavigateToPose, self.action_name)

        self._sent = False
        self.timer = self.create_timer(0.5, self._tick)

        self.get_logger().info(
            f"GpsGoalSender ready. frame_id={self.frame_id}, base_frame={self.robot_base_frame}, action={self.action_name}"
        )

    def _have_required_tf(self) -> bool:
        if not self.wait_for_tf:
            return True
        # map -> base_link 변환이 생길 때까지 대기(로컬라이제이션 준비 확인용)
        try:
            ok = self.tf_buffer.can_transform(
                self.frame_id,
                self.robot_base_frame,
                Time(),
                timeout=Duration(seconds=0.1),
            )
            return bool(ok)
        except Exception:
            return False

    def _compute_goal_xy_utm(self):
        # datum과 goal을 같은 UTM zone으로 변환 후 차분
        zone = self.utm_zone if self.utm_zone != 0 else utm_zone_from_lon(self.datum_lon)
        epsg = epsg_utm(zone, self.datum_lat)

        if _HAS_PYPROJ:
            tfm = Transformer.from_crs("EPSG:4326", f"EPSG:{epsg}", always_xy=True)
            e0, n0 = tfm.transform(self.datum_lon, self.datum_lat)
            e1, n1 = tfm.transform(self.goal_lon, self.goal_lat)
            return (float(e1 - e0), float(n1 - n0), zone, epsg, "utm(pyproj)")
        else:
            # fallback: 지오데식(거리+방위각)로 ENU 근사
            inv = Geodesic.WGS84.Inverse(self.datum_lat, self.datum_lon, self.goal_lat, self.goal_lon)
            s12 = float(inv['s12'])
            azi1 = math.radians(float(inv['azi1']))  # deg clockwise from North
            east = s12 * math.sin(azi1)
            north = s12 * math.cos(azi1)
            return (float(east), float(north), zone, epsg, "geodesic(fallback)")

    def _tick(self):
        if self._sent:
            return

        # 1) Action server 준비?
        if not self._ac.wait_for_server(timeout_sec=self.action_wait_timeout_sec):
            self.get_logger().info(f"Waiting action server '{self.action_name}' ...")
            return

        # 2) TF 준비?(map->base_link)
        if not self._have_required_tf():
            self.get_logger().info(f"Waiting TF {self.frame_id} -> {self.robot_base_frame} ...")
            return

        # 3) goal 계산 및 전송
        x, y, zone, epsg, method = self._compute_goal_xy_utm()
        yaw_rad = math.radians(self.goal_yaw_deg)
        qx, qy, qz, qw = yaw_to_quat(yaw_rad)

        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        self.get_logger().info(
            f"[SEND] datum=({self.datum_lat:.8f},{self.datum_lon:.8f}) goal=({self.goal_lat:.8f},{self.goal_lon:.8f}) "
            f"-> map(x,y)=({x:.2f},{y:.2f})m yaw={self.goal_yaw_deg:.1f}deg "
            f"zone={zone} epsg={epsg} method={method}"
        )

        goal = NavigateToPose.Goal()
        goal.pose = pose

        fut = self._ac.send_goal_async(goal, feedback_callback=self._fb)
        fut.add_done_callback(self._goal_resp)

        self._sent = True
        self.timer.cancel()

    def _goal_resp(self, future):
        gh = future.result()
        if not gh.accepted:
            self.get_logger().error("Goal rejected.")
            return
        self.get_logger().info("Goal accepted.")
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(self._result)

    def _result(self, future):
        status = future.result().status
        self.get_logger().info(f"Navigation finished. status={status}")

    def _fb(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"Feedback: dist_remaining={fb.distance_remaining:.2f} m, speed={fb.speed:.2f} m/s"
        )


def main():
    rclpy.init()
    node = GpsGoalSender()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
