#!/usr/bin/env python3
"""/imu_fast/data (every physics step, 1 kHz) -> /imu/avg at 100 Hz: the mean angular velocity and acceleration over each
10 ms, which is the delta angle and delta velocity of the interval divided by its length. Stamped at the middle of the
interval, where the mean rate of a smoothly varying signal equals the instantaneous one to second order; orientation from
the sample nearest that middle, covariances of one sample divided by the number averaged. Each sample's rate is held over the step that ends at its stamp (zero-order
hold), so a dropped sample lengthens the step instead of biasing the mean."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu


class Block:
    """Accumulates zero-order-held samples; mean() over the time they cover. No ROS, tested in tests/."""

    def __init__(self, period=0.01):
        self.period, self.t_prev, self.t0 = period, None, None
        self.w = np.zeros(3); self.a = np.zeros(3); self.T = 0.0; self.msgs = []

    def add(self, t, w, a, msg=None):
        """Returns (t_mid, mean w, mean a, msg nearest t_mid, samples) when a block of period s is complete, else None."""
        if self.t_prev is None or t <= self.t_prev:
            self.t_prev = t; return None
        dt = t - self.t_prev; self.t_prev = t
        if self.t0 is None:
            self.t0 = t - dt
        self.w += np.asarray(w) * dt; self.a += np.asarray(a) * dt; self.T += dt; self.msgs.append((t, msg))
        if self.T < self.period - 1e-6:
            return None
        mid = self.t0 + 0.5 * self.T
        out = (mid, self.w / self.T, self.a / self.T, min(self.msgs, key=lambda m: abs(m[0] - mid))[1], len(self.msgs))
        self.t0 = t; self.w = np.zeros(3); self.a = np.zeros(3); self.T = 0.0; self.msgs = []
        return out


class ImuAvg(Node):
    def __init__(self):
        super().__init__('imu_avg')
        self.block = Block(self.declare_parameter('period', 0.01).value)
        self.pub = self.create_publisher(Imu, 'imu/avg', qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu_fast/data', self.on_imu, qos_profile_sensor_data)

    def on_imu(self, m):
        w, a = m.angular_velocity, m.linear_acceleration
        r = self.block.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, (w.x, w.y, w.z), (a.x, a.y, a.z), m)
        if r is None:
            return
        mid, wm, am, src, k = r
        o = Imu(); o.header.frame_id = src.header.frame_id; o.header.stamp = Time(nanoseconds=int(round(mid * 1e9))).to_msg()
        o.orientation = src.orientation; o.orientation_covariance = src.orientation_covariance
        o.angular_velocity.x, o.angular_velocity.y, o.angular_velocity.z = (float(v) for v in wm)
        o.linear_acceleration.x, o.linear_acceleration.y, o.linear_acceleration.z = (float(v) for v in am)
        o.angular_velocity_covariance = [c / k for c in src.angular_velocity_covariance]        # mean of k independent samples
        o.linear_acceleration_covariance = [c / k for c in src.linear_acceleration_covariance]
        self.pub.publish(o)


def main():
    rclpy.init(); rclpy.spin(ImuAvg())


if __name__ == '__main__':
    main()
