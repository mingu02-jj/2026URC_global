#!/usr/bin/env python3
"""
gnss_heading: UBX-NAV-RELPOSNED heading -> sensor_msgs/Imu (yaw-only)

Input  : ublox_ubx_msgs/UBXNavRelPosNED  (topic default: /mr02b/ubx_nav_rel_pos_ned)
Output : sensor_msgs/Imu (topic default: /imu/gnss_heading)

Heading conversion:
- u-blox relPosHeading: 0 deg = North, +CW (toward East), scale 1e-5 deg
- REP-103 ENU yaw: 0 rad = East, +CCW
=> yaw_deg = 90 - heading_deg  (then add yaw_offset_deg)

Covariance:
- accHeading: scale 1e-5 deg
We treat it as 1-sigma (typical interpretation of "accuracy") and convert to yaw variance in rad^2.
"""

import math
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32
from ublox_ubx_msgs.msg import UBXNavRelPosNED


def wrap_to_pi(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class LastMeasurement:
    stamp: rclpy.time.Time
    yaw_rad: float
    yaw_std_rad: float
    valid: bool


class GnssHeadingBridge(Node):
    def __init__(self) -> None:
        super().__init__("gnss_heading_bridge")

        # --- parameters (production defaults) ---
        self.declare_parameter("input_topic", "/mr02b/ubx_nav_rel_pos_ned")
        self.declare_parameter("output_imu_topic", "/imu/gnss_heading")
        self.declare_parameter("output_frame_id", "base_link")

        # debug topics
        self.declare_parameter("output_yaw_deg_topic", "/gnss_heading/yaw_deg")
        self.declare_parameter("output_valid_topic", "/gnss_heading/valid")

        # gating (set to True/2 for competition)
        self.declare_parameter("require_gnss_fix_ok", True)
        self.declare_parameter("require_diff_soln", True)
        self.declare_parameter("require_rel_pos_valid", True)
        self.declare_parameter("require_heading_valid", True)
        self.declare_parameter("min_carr_soln", 1)  # 1=float, 2=fixed

        # optional gates (disabled by default to avoid surprise invalids)
        self.declare_parameter("reject_normalized", False)
        self.declare_parameter("enable_baseline_gate", False)
        self.declare_parameter("min_baseline_m", 0.2)
        self.declare_parameter("max_baseline_m", 5.0)
        self.declare_parameter("enable_acc_gate", False)
        self.declare_parameter("max_acc_heading_deg", 5.0)

        # calibration
        self.declare_parameter("yaw_offset_deg", 0.0)

        # output behavior
        self.declare_parameter("publish_rate_hz", 20.0)       # keep EKF fed even if input jittery
        self.declare_parameter("max_input_age_sec", 1.0)      # beyond this -> invalid
        self.declare_parameter("hold_last_when_invalid", True)

        # covariance tuning
        self.declare_parameter("roll_pitch_covariance", 1e6)  # we don't claim roll/pitch
        self.declare_parameter("min_yaw_std_deg", 0.05)        # floor

        in_topic = self.get_parameter("input_topic").value
        out_imu = self.get_parameter("output_imu_topic").value
        self._frame_id = self.get_parameter("output_frame_id").value
        self._yaw_deg_topic = self.get_parameter("output_yaw_deg_topic").value
        self._valid_topic = self.get_parameter("output_valid_topic").value

        self._pub_imu = self.create_publisher(Imu, out_imu, qos_profile_sensor_data)
        self._pub_yaw = self.create_publisher(Float32, self._yaw_deg_topic, 10)
        self._pub_valid = self.create_publisher(Bool, self._valid_topic, 10)

        self._sub = self.create_subscription(UBXNavRelPosNED, in_topic, self._on_relposned, qos_profile_sensor_data)

        self._last: Optional[LastMeasurement] = None
        self._last_input_time: Optional[rclpy.time.Time] = None

        rate = float(self.get_parameter("publish_rate_hz").value)
        if rate > 0.0:
            self._timer = self.create_timer(1.0 / rate, self._on_timer)
        else:
            self._timer = None

        self.get_logger().info(f"[gnss_heading] input : {in_topic}")
        self.get_logger().info(f"[gnss_heading] output: {out_imu} (frame_id={self._frame_id})")
        self.get_logger().info(f"[gnss_heading] debug : {self._yaw_deg_topic}, {self._valid_topic}")

    # ---------- message parsing helpers ----------
    @staticmethod
    def heading_deg(msg: UBXNavRelPosNED) -> float:
        return msg.rel_pos_heading * 1e-5

    @staticmethod
    def acc_heading_deg(msg: UBXNavRelPosNED) -> float:
        return msg.acc_heading * 1e-5

    @staticmethod
    def baseline_m(msg: UBXNavRelPosNED) -> float:
        # rel_pos_length [cm], rel_pos_hp_length [0.1mm] => 0.01cm per unit => convert to cm then to m
        return (msg.rel_pos_length + (msg.rel_pos_hp_length * 1e-2)) * 0.01

    # ---------- validity gating ----------
    def is_valid(self, msg: UBXNavRelPosNED) -> bool:
        if self.get_parameter("require_gnss_fix_ok").value and not msg.gnss_fix_ok:
            return False
        if self.get_parameter("require_diff_soln").value and not msg.diff_soln:
            return False
        if self.get_parameter("require_rel_pos_valid").value and not msg.rel_pos_valid:
            return False
        if self.get_parameter("require_heading_valid").value and not msg.rel_pos_heading_valid:
            return False

        if int(msg.carr_soln.status) < int(self.get_parameter("min_carr_soln").value):
            return False

        if self.get_parameter("reject_normalized").value and msg.rel_pos_normalized:
            return False

        if self.get_parameter("enable_baseline_gate").value:
            b = self.baseline_m(msg)
            mn = float(self.get_parameter("min_baseline_m").value)
            mx = float(self.get_parameter("max_baseline_m").value)
            if (mn > 0.0 and b < mn) or (mx > 0.0 and b > mx):
                return False

        if self.get_parameter("enable_acc_gate").value:
            acc = self.acc_heading_deg(msg)
            mxacc = float(self.get_parameter("max_acc_heading_deg").value)
            if mxacc > 0.0 and acc > mxacc:
                return False

        return True

    # ---------- publishing ----------
    def publish_measurement(self, stamp, yaw_rad: float, yaw_std_rad: float, valid: bool) -> None:
        yaw_rad = wrap_to_pi(yaw_rad)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self._frame_id

        # yaw-only quaternion (roll=pitch=0)
        half = 0.5 * yaw_rad
        imu.orientation.x = 0.0
        imu.orientation.y = 0.0
        imu.orientation.z = math.sin(half)
        imu.orientation.w = math.cos(half)

        # not providing gyro/accel
        imu.angular_velocity_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0

        rp_cov = float(self.get_parameter("roll_pitch_covariance").value)
        yaw_var = max(yaw_std_rad * yaw_std_rad, 1e-12)

        imu.orientation_covariance = [
            rp_cov, 0.0,   0.0,
            0.0,   rp_cov, 0.0,
            0.0,   0.0,   yaw_var
        ]

        self._pub_imu.publish(imu)

        d = Float32()
        d.data = math.degrees(yaw_rad)
        self._pub_yaw.publish(d)

        v = Bool()
        v.data = bool(valid)
        self._pub_valid.publish(v)

    def _compute_yaw(self, msg: UBXNavRelPosNED) -> (float, float):
        # heading -> yaw
        heading = self.heading_deg(msg)
        yaw_offset = float(self.get_parameter("yaw_offset_deg").value)
        yaw_deg = 90.0 - heading + yaw_offset
        yaw_rad = math.radians(yaw_deg)

        # std from accHeading with floor
        acc_deg = self.acc_heading_deg(msg)
        floor_deg = float(self.get_parameter("min_yaw_std_deg").value)
        std_deg = max(acc_deg, floor_deg)
        std_rad = math.radians(std_deg)
        return yaw_rad, std_rad

    # ---------- callbacks ----------
    def _on_relposned(self, msg: UBXNavRelPosNED) -> None:
        self._last_input_time = self.get_clock().now()

        valid = self.is_valid(msg)
        if valid:
            yaw_rad, yaw_std = self._compute_yaw(msg)
            self._last = LastMeasurement(stamp=self.get_clock().now(), yaw_rad=yaw_rad, yaw_std_rad=yaw_std, valid=True)
            # publish immediately (low latency)
            self.publish_measurement(msg.header.stamp, yaw_rad, yaw_std, True)
            return

        # invalid input: optionally hold last with huge covariance, but publish validity false
        if self.get_parameter("hold_last_when_invalid").value and self._last is not None:
            self._last = LastMeasurement(stamp=self.get_clock().now(), yaw_rad=self._last.yaw_rad, yaw_std_rad=math.radians(999.0), valid=False)
            self.publish_measurement(msg.header.stamp, self._last.yaw_rad, self._last.yaw_std_rad, False)
        else:
            v = Bool()
            v.data = False
            self._pub_valid.publish(v)

    def _on_timer(self) -> None:
        # If publish_rate_hz > 0, keep publishing the latest (helps EKF sensor_timeout)
        if self._last is None:
            return

        now = self.get_clock().now()
        max_age = float(self.get_parameter("max_input_age_sec").value)
        if self._last_input_time is None or (now - self._last_input_time).nanoseconds * 1e-9 > max_age:
            # stale -> invalid
            if self.get_parameter("hold_last_when_invalid").value:
                self.publish_measurement(self.get_clock().now().to_msg(), self._last.yaw_rad, math.radians(999.0), False)
            else:
                v = Bool()
                v.data = False
                self._pub_valid.publish(v)
            return

        # fresh -> republish last (same cov)
        self.publish_measurement(self.get_clock().now().to_msg(), self._last.yaw_rad, self._last.yaw_std_rad, self._last.valid)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GnssHeadingBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
