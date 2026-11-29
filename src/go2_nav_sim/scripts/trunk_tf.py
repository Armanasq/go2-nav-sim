#!/usr/bin/env python3
"""TF base_footprint -> base_link from the IMU and the legs, replacing CHAMP's constant (0, 0, 0.426) (sim.launch.py base_tf:=legs).

  rotation   : roll and pitch of /imu/data (imu_link is aligned with base_link), yaw zero: base_footprint is the
               gravity-aligned frame under the trunk
  height     : the foot positions in base_link come from TF (robot_state_publisher: /joint_states + the URDF legs), are rotated
               into that gravity-aligned frame, and the height is minus the mean z of the n_stance lowest feet plus the foot
               radius (the foot link origin is the centre of a 0.02 m sphere). Two lowest: in a trot two feet are on the ground.
Published at `rate` Hz, stamped with the current (sim) time."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

FEET = ('lf_foot_link', 'rf_foot_link', 'lh_foot_link', 'rh_foot_link')      # go2_config links.yaml


def roll_pitch(q):
    """(roll, pitch) of a quaternion (x, y, z, w), ZYX Euler angles."""
    x, y, z, w = q
    return math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))


def level(roll, pitch):
    """Rotation from base_link to the frame with the same yaw and z along gravity: Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])


def trunk_height(feet, roll, pitch, foot_radius=0.02, n_stance=2):
    """Height of base_link above the ground. feet: Nx3 foot centres in base_link."""
    z = np.sort((np.asarray(feet, float) @ level(roll, pitch).T)[:, 2])
    return float(-z[:n_stance].mean() + foot_radius)


def quat_rp(roll, pitch):
    """Quaternion (x, y, z, w) of Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return sr * cp, cr * sp, -sr * sp, cr * cp


class TrunkTf(Node):
    def __init__(self):
        super().__init__('trunk_tf')
        P = self.declare_parameter
        self.base, self.foot_r, self.n = P('base_frame', 'base_link').value, P('foot_radius', 0.02).value, P('n_stance', 2).value
        self.tf = Buffer(); TransformListener(self.tf, self)
        self.out = TransformBroadcaster(self)
        self.rp = None
        self.create_subscription(Imu, 'imu/data', lambda m: setattr(self, 'rp', roll_pitch(  # type: ignore[reportAttributeAccessIssue]
            (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w))), qos_profile_sensor_data)
        self.create_timer(1.0 / P('rate', 50.0).value, self.tick)

    def tick(self):
        if self.rp is None:
            return
        try:
            feet = [self.tf.lookup_transform(self.base, f, Time()).transform.translation for f in FEET]
        except Exception as e:                                              # robot_state_publisher not up yet
            self.get_logger().warn(f'no foot TF yet: {e}', throttle_duration_sec=5.0); return
        roll, pitch = self.rp
        h = trunk_height([(p.x, p.y, p.z) for p in feet], roll, pitch, self.foot_r, self.n)
        t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'base_footprint', self.base
        t.transform.translation.z = h
        r = t.transform.rotation; r.x, r.y, r.z, r.w = quat_rp(roll, pitch)
        self.out.sendTransform(t)


def main():
    rclpy.init(); rclpy.spin(TrunkTf())


if __name__ == '__main__':
    main()
