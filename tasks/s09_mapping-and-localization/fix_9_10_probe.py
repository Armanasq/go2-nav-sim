#!/usr/bin/env python3
"""9.10 probe: init AMCL at the start, teleport to --to, stand still, save one /scan and the particle cloud -> npz.
usage: /usr/bin/python3 fix_9_10_probe.py OUT.npz"""
import sys, math, numpy as np, rclpy, json
from sensor_msgs.msg import LaserScan
import loc as L
from gazebo_msgs.srv import SetEntityState
from std_srvs.srv import Empty
fit = json.load(open('results/9.10_map/rooms_score.json'))['fit']
rclpy.init(); n = L.Loc(); scans = []
n.create_subscription(LaserScan, 'scan', scans.append, rclpy.qos.qos_profile_sensor_data)
L.initial_pose(n, fit, (0, 0, 0)); n.spin_for(3.0)
to = (0.5, 1.5, math.pi)
req = SetEntityState.Request(); s = req.state; s.name, s.reference_frame = 'go2', 'world'
s.pose.position.x, s.pose.position.y, s.pose.position.z = to[0], to[1], 0.3
s.pose.orientation.z, s.pose.orientation.w = math.sin(to[2]/2), math.cos(to[2]/2)
print(n.call(n.create_client(SetEntityState, '/gazebo/set_entity_state'), req).success)
n.spin_for(3.0); scans.clear(); n.spin_for(1.0)
sc = scans[-1]
np.savez(sys.argv[1], ranges=np.array(sc.ranges), amin=sc.angle_min, inc=sc.angle_increment, gt=n.gt, to=to)
print('gt', n.gt, 'n', len(sc.ranges))
