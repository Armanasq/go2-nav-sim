"""7.08: clouds moved into base_footprint with the transform valid at each cloud's own stamp, as lidar_odom.py does.
run.Probe.to_base asks the tf buffer for the latest transform. With base_tf:=legs that transform carries the trunk's roll and
pitch and changes at every trunk_tf sample, and run.py converts the recorded clouds after the walk, so every cloud was levelled
with the tilt of the final standing pose instead of its own."""
import numpy as np
import rclpy.time
import tf2_ros
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
from sensor_msgs_py import point_cloud2


class AtStamp:
    """Stands in for run.Probe in run.scan_pairs: to_base(m) uses the transform at m.header.stamp. Create it before the walk
    (its own tf buffer keeps 120 s) and call close() afterwards."""

    def __init__(self, node):
        self.buf = tf2_ros.Buffer(cache_time=Duration(seconds=120.0))
        self.listener = tf2_ros.TransformListener(self.buf, node)

    def to_base(self, m, frame='base_footprint'):
        T = self.buf.lookup_transform(frame, m.header.frame_id, rclpy.time.Time.from_msg(m.header.stamp), Duration(seconds=1.0)).transform
        R = Rotation.from_quat([T.rotation.x, T.rotation.y, T.rotation.z, T.rotation.w]).as_matrix()
        P = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).astype(float)
        return P @ R.T + np.array([T.translation.x, T.translation.y, T.translation.z])

    def close(self):
        self.listener.unregister()
