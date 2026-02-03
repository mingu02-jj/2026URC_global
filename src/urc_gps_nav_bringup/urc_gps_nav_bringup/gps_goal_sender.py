#!/usr/bin/env python3
import math
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState

# 좌표 변환 (pyproj)
try:
    import pyproj
except ImportError:
    pyproj = None


def yaw_to_quat(yaw_rad: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw_rad * 0.5)
    q.z = math.sin(yaw_rad * 0.5)
    q.x = 0.0
    q.y = 0.0
    return q


@dataclass
class RetryConfig:
    total_timeout_s: float = 60.0   # 전체 대기/재시도 제한
    first_interval_s: float = 0.8   # 첫 재시도 간격
    max_interval_s: float = 5.0     # 최대 재시도 간격
    backoff: float = 1.6            # 지수 백오프


class GpsGoalSender(Node):
    """
    - datum(lat, lon) 과 goal(lat, lon)을 UTM으로 변환해서 map(x,y)로 goal 생성
    - Nav2(bt_navigator)가 ACTIVE & navigate_to_pose 서버 준비 후 goal send
    - goal이 rejected면 wall-time 기반 재시도
    """

    def __init__(self):
        super().__init__('gps_goal_sender')

        # NOTE: use_sim_time은 ROS2에서 이미 선언돼 있을 수 있어서 declare_parameter 하면 죽을 수 있음.
        # 필요하면 존재 확인 후 읽기만 한다.
        if self.has_parameter('use_sim_time'):
            try:
                sim = self.get_parameter('use_sim_time').value
                self.get_logger().info(f"use_sim_time (predeclared) = {sim}")
            except Exception:
                pass

        # ---- 파라미터 선언 (use_sim_time 제외) ----
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('action_name', 'navigate_to_pose')

        self.declare_parameter('datum_lat', 0.0)
        self.declare_parameter('datum_lon', 0.0)

        self.declare_parameter('goal_lat', 0.0)
        self.declare_parameter('goal_lon', 0.0)
        self.declare_parameter('goal_yaw_deg', 0.0)

        # UTM zone / epsg를 자동으로 잡을지, 강제할지
        self.declare_parameter('force_utm_zone', 0)     # 0이면 자동
        self.declare_parameter('force_northern', True)  # 북반구/남반구 강제(자동 zone일 때도 사용)
        self.declare_parameter('utm_method', 'utm(pyproj)')  # 로그용

        # Nav2 준비 확인 대상
        self.declare_parameter('bt_navigator_get_state_srv', '/bt_navigator/get_state')

        # retry
        self.declare_parameter('total_timeout_s', 60.0)
        self.declare_parameter('first_interval_s', 0.8)
        self.declare_parameter('max_interval_s', 5.0)
        self.declare_parameter('backoff', 1.6)

        # 내부 설정
        self.frame_id = self.get_parameter('frame_id').value
        self.base_frame = self.get_parameter('base_frame').value
        self.action_name = self.get_parameter('action_name').value
        self.get_state_srv_name = self.get_parameter('bt_navigator_get_state_srv').value

        self.retry_cfg = RetryConfig(
            total_timeout_s=float(self.get_parameter('total_timeout_s').value),
            first_interval_s=float(self.get_parameter('first_interval_s').value),
            max_interval_s=float(self.get_parameter('max_interval_s').value),
            backoff=float(self.get_parameter('backoff').value),
        )

        # Action client
        self._ac = ActionClient(self, NavigateToPose, self.action_name)

        # Lifecycle GetState client (bt_navigator)
        self._get_state_cli = self.create_client(GetState, self.get_state_srv_name)

        # pyproj 준비
        if pyproj is None:
            self.get_logger().error("pyproj가 없습니다. `pip install pyproj` 후 다시 실행하세요.")
        else:
            self.get_logger().info("pyproj OK")

        self.get_logger().info(
            f"GpsGoalSender ready. frame_id={self.frame_id}, base_frame={self.base_frame}, action={self.action_name}"
        )

        # 노드 시작하자마자 1회만 실행 (하지만 내부에서 준비될 때까지 wait+retry)
        self._run_once()

    # --------------------------
    # 준비 확인 로직 (wall-time)
    # --------------------------
    def _wait_for_bt_navigator_active(self, deadline_mono: float) -> bool:
        """
        /bt_navigator/get_state 가 ACTIVE(3) 될 때까지 대기.
        service가 안 뜨면 계속 대기(마감까지).
        """
        ACTIVE_ID = 3

        while time.monotonic() < deadline_mono:
            # 서비스 준비 대기 (rclpy의 wait_for_service는 ROS time 영향 덜 받음)
            if not self._get_state_cli.wait_for_service(timeout_sec=0.2):
                self.get_logger().info(f"Waiting service {self.get_state_srv_name} ...")
                rclpy.spin_once(self, timeout_sec=0.05)
                continue

            req = GetState.Request()
            future = self._get_state_cli.call_async(req)
            # future 완료 대기 (wall time 루프)
            t0 = time.monotonic()
            while (not future.done()) and (time.monotonic() - t0 < 1.0) and (time.monotonic() < deadline_mono):
                rclpy.spin_once(self, timeout_sec=0.05)

            if not future.done():
                continue

            try:
                state = future.result().current_state
                # state.id: 0 unknown, 1 unconfigured, 2 inactive, 3 active, ...
                if state.id == ACTIVE_ID:
                    self.get_logger().info("bt_navigator lifecycle state: ACTIVE")
                    return True
                else:
                    self.get_logger().info(f"bt_navigator lifecycle state: {state.id} ({state.label}) -> wait ACTIVE")
            except Exception as e:
                self.get_logger().warn(f"GetState call failed: {e}")

        return False

    def _wait_for_action_server(self, deadline_mono: float) -> bool:
        """
        navigate_to_pose action server 준비 대기
        """
        while time.monotonic() < deadline_mono:
            if self._ac.wait_for_server(timeout_sec=0.2):
                self.get_logger().info(f"Action server '{self.action_name}' is ready.")
                return True
            self.get_logger().info(f"Waiting action server '{self.action_name}' ...")
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    # --------------------------
    # 위경도 -> map(x,y) 변환
    # --------------------------
    def _latlon_to_utm(self, lat: float, lon: float, force_zone: int, northern: bool) -> Tuple[float, float, int, int]:
        """
        return: (E, N, zone, epsg)
        """
        if pyproj is None:
            raise RuntimeError("pyproj not available")

        if force_zone and int(force_zone) != 0:
            zone = int(force_zone)
        else:
            zone = int(math.floor((lon + 180.0) / 6.0) + 1)

        # EPSG: 북반구 326xx, 남반구 327xx
        epsg = (32600 + zone) if northern else (32700 + zone)

        transformer = pyproj.Transformer.from_crs("EPSG:4326", f"EPSG:{epsg}", always_xy=True)
        e, n = transformer.transform(lon, lat)
        return float(e), float(n), zone, epsg

    def _build_goal_pose_stamped(self) -> Tuple[PoseStamped, str]:
        datum_lat = float(self.get_parameter('datum_lat').value)
        datum_lon = float(self.get_parameter('datum_lon').value)
        goal_lat = float(self.get_parameter('goal_lat').value)
        goal_lon = float(self.get_parameter('goal_lon').value)
        goal_yaw_deg = float(self.get_parameter('goal_yaw_deg').value)

        force_zone = int(self.get_parameter('force_utm_zone').value)
        northern = bool(self.get_parameter('force_northern').value)
        method = str(self.get_parameter('utm_method').value)

        # datum / goal -> UTM
        E0, N0, zone, epsg = self._latlon_to_utm(datum_lat, datum_lon, force_zone, northern)
        Eg, Ng, _, _ = self._latlon_to_utm(goal_lat, goal_lon, zone, northern)

        # map 좌표: 좌하단 datum을 (0,0)으로 잡았다는 전제
        # map_x = Eg - E0
        # map_y = Ng - N0
        map_x = Eg - E0
        map_y = Ng - N0

        yaw = math.radians(goal_yaw_deg)

        msg = PoseStamped()
        msg.header.frame_id = self.frame_id
        # stamp는 0으로 두면 Nav2가 내부적으로 현재 time 쓰거나 TF 기준으로 처리됨.
        # (rosbag/use_sim_time 혼재시 stamp 찍는 게 오히려 문제될 때가 있어 기본 0 유지)
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0

        msg.pose.position.x = float(map_x)
        msg.pose.position.y = float(map_y)
        msg.pose.position.z = 0.0
        msg.pose.orientation = yaw_to_quat(yaw)

        log = (
            f"[SEND] datum=({datum_lat:.8f},{datum_lon:.8f}) "
            f"goal=({goal_lat:.8f},{goal_lon:.8f}) -> map(x,y)=({map_x:.2f},{map_y:.2f})m "
            f"yaw={goal_yaw_deg:.1f}deg zone={zone} epsg={epsg} method={method}"
        )
        return msg, log

    # --------------------------
    # Goal send + retry
    # --------------------------
    def _send_goal_once(self, pose: PoseStamped) -> Tuple[bool, Optional[str]]:
        goal = NavigateToPose.Goal()
        goal.pose = pose

        future = self._ac.send_goal_async(goal)

        # goal_response 기다리기 (wall-time)
        t0 = time.monotonic()
        while (not future.done()) and (time.monotonic() - t0 < 3.0):
            rclpy.spin_once(self, timeout_sec=0.05)

        if not future.done():
            return False, "goal_response timeout"

        try:
            goal_handle = future.result()
        except Exception as e:
            return False, f"send_goal_async exception: {e}"

        if not goal_handle.accepted:
            return False, "Goal rejected (not accepted)"

        self.get_logger().info("Goal accepted. Waiting result...")

        result_future = goal_handle.get_result_async()
        # 결과는 오래 걸릴 수 있으니 여기서는 기다리지 않고 return
        # (원하면 여기서 끝까지 기다릴 수 있음)
        return True, None

    def _run_once(self):
        deadline = time.monotonic() + self.retry_cfg.total_timeout_s

        # 1) bt_navigator ACTIVE 대기
        if not self._wait_for_bt_navigator_active(deadline):
            self.get_logger().error("Timeout waiting bt_navigator ACTIVE. Abort sending goal.")
            return

        # 2) action server 준비 대기
        if not self._wait_for_action_server(deadline):
            self.get_logger().error(f"Timeout waiting action server {self.action_name}. Abort sending goal.")
            return

        # 3) goal 생성
        try:
            pose, log = self._build_goal_pose_stamped()
            self.get_logger().info(log)
        except Exception as e:
            self.get_logger().error(f"Failed building goal: {e}")
            return

        # 4) rejected 재시도 (wall-time backoff)
        interval = self.retry_cfg.first_interval_s
        attempt = 1
        while time.monotonic() < deadline:
            ok, reason = self._send_goal_once(pose)
            if ok:
                return

            self.get_logger().warn(f"Attempt {attempt}: send failed: {reason}. retry after {interval:.1f}s")
            # wall sleep (use_sim_time 영향 없음)
            time.sleep(interval)
            interval = min(self.retry_cfg.max_interval_s, interval * self.retry_cfg.backoff)
            attempt += 1

        self.get_logger().error("Timeout: could not get goal accepted within retry window.")


def main():
    rclpy.init()
    node = GpsGoalSender()
    # 이 노드는 goal 보내고 끝내도 되지만, 로그/추가 확장 대비해서 spin 조금 유지 가능
    # 여기서는 바로 종료해도 OK.
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
