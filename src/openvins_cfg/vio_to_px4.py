#!/usr/bin/env python3
"""
vio_to_px4.py - OpenVINS /ov_msckf/odomimu -> PX4 /fmu/in/vehicle_visual_odometry

Ramki:
  OpenVINS global : gravity-aligned, z w gore, yaw = heading OAK-a w chwili init (FLU)
  OAK IMU         : == base_link (FLU) w x500_oak_d (montaz bez rotacji)
  PX4             : pose_frame = FRD (dowolny heading, EKF2 sam dolicza obrot do NED)
                    velocity_frame = BODY_FRD (odomimu ma twist w ramce IMU)
  FLU -> FRD      : S = diag(1,-1,-1) = Rx(pi)
                    p' = S p,  v' = S v,  q' = S q S -> (w, x, -y, -z)

Timestamp: header.stamp z OpenVINS = czas symulacji gz = zegar PX4 SITL (lockstep).

Uruchomienie (w kontenerze, z zrodlowanym px4_msgs):
  python3 vio_to_px4.py
  python3 vio_to_px4.py --ros-args -p rate_hz:=30.0 -p out_topic:=/fmu/in/vehicle_visual_odometry
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry

NAN = float('nan')


class VioToPx4(Node):
    def __init__(self):
        super().__init__('vio_to_px4')
        self.declare_parameter('in_topic', '/ov_msckf/odomimu')
        self.declare_parameter('out_topic', '/fmu/in/vehicle_visual_odometry')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('min_pos_var', 1e-4)   # [m^2]   (1 cm)
        self.declare_parameter('min_ori_var', 1e-4)   # [rad^2]
        self.declare_parameter('min_vel_var', 1e-4)   # [m^2/s^2]

        in_topic = self.get_parameter('in_topic').value
        out_topic = self.get_parameter('out_topic').value
        self.min_dt_us = 1e6 / float(self.get_parameter('rate_hz').value)
        self.min_pos_var = float(self.get_parameter('min_pos_var').value)
        self.min_ori_var = float(self.get_parameter('min_ori_var').value)
        self.min_vel_var = float(self.get_parameter('min_vel_var').value)

        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(VehicleOdometry, out_topic, qos_px4)
        self.sub = self.create_subscription(Odometry, in_topic, self.cb, 10)

        self.last_out_us = None
        self.n_in = 0
        self.n_out = 0
        self.n_bad = 0
        self.last_frd = None
        self.last_stamp_us = None
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'{in_topic} -> {out_topic} @ {1e6 / self.min_dt_us:.0f} Hz (FLU->FRD)')

    @staticmethod
    def _var(cov, i, floor):
        v = cov[i]
        return max(v, floor) if math.isfinite(v) else floor

    def cb(self, msg: Odometry):
        self.n_in += 1
        t_us = msg.header.stamp.sec * 1_000_000 + msg.header.stamp.nanosec // 1000
        if self.last_out_us is not None and (t_us - self.last_out_us) < self.min_dt_us:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        vals = (p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z)
        if not all(math.isfinite(x) for x in vals):
            self.n_bad += 1
            return

        pc = msg.pose.covariance
        tc = msg.twist.covariance

        out = VehicleOdometry()
        out.timestamp = t_us
        out.timestamp_sample = t_us
        out.pose_frame = VehicleOdometry.POSE_FRAME_FRD
        out.position = [p.x, -p.y, -p.z]
        out.q = [q.w, q.x, -q.y, -q.z]
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
        out.velocity = [v.x, -v.y, -v.z]
        out.angular_velocity = [NAN, NAN, NAN]
        out.position_variance = [self._var(pc, i, self.min_pos_var) for i in (0, 7, 14)]
        out.orientation_variance = [self._var(pc, i, self.min_ori_var) for i in (21, 28, 35)]
        out.velocity_variance = [self._var(tc, i, self.min_vel_var) for i in (0, 7, 14)]
        out.reset_counter = 0
        out.quality = 100

        self.pub.publish(out)
        self.last_out_us = t_us
        self.n_out += 1
        self.last_frd = out.position
        self.last_stamp_us = t_us

    def report(self):
        if self.last_frd is None:
            self.get_logger().info(f'czekam na {self.sub.topic_name} (in={self.n_in}, nan={self.n_bad})')
            return
        x, y, z = self.last_frd
        self.get_logger().info(
            f'in={self.n_in} out={self.n_out} nan={self.n_bad} | '
            f'FRD pos=({x:+.2f}, {y:+.2f}, {z:+.2f}) m | t={self.last_stamp_us / 1e6:.2f} s')


def main():
    rclpy.init()
    node = VioToPx4()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
