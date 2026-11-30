"""The course simulator (src/go2_nav_sim/launch/sim.launch.py, same arguments) with the robot built from diag_6_01.xacro, which
adds /imu_fast/data (the same IMU sampled at the 1 kHz physics rate). The launch source is read and only the robot
description path is swapped, so every other setting stays the course's."""
import os
from ament_index_python.packages import get_package_share_directory as share

HERE = os.path.dirname(os.path.abspath(__file__))
_path = os.path.join(share('go2_nav_sim'), 'launch/sim.launch.py')
_old = "os.path.join(me, 'urdf/go2_nav.xacro')"
_src = open(_path).read()
assert _src.count(_old) == 1, f'{_path} changed: robot description path not found'
_ns = {'__file__': _path}
exec(compile(_src.replace(_old, repr(os.path.join(HERE, 'diag_6_01.xacro'))), _path, 'exec'), _ns)
generate_launch_description = _ns['generate_launch_description']
