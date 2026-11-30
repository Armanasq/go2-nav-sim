"""The course simulator (src/go2_nav_sim/launch/sim.launch.py, same arguments) with the robot built from fix_6_01.xacro, which
sets maxVel on the four foot links (ODE's cap on the velocity that pushes a penetrating contact out; SDF default 0.01 m/s), so
the foot spheres and not the calf boxes carry the trunk. The value is read from $S601_MAXVEL (default 100). The launch source is
read and only the robot description path is swapped, so every other setting stays the course's."""
import os
from ament_index_python.packages import get_package_share_directory as share

HERE = os.path.dirname(os.path.abspath(__file__))
_path = os.path.join(share('go2_nav_sim'), 'launch/sim.launch.py')
_old = "os.path.join(me, 'urdf/go2_nav.xacro')"
_src = open(_path).read()
assert _src.count(_old) == 1, f'{_path} changed: robot description path not found'
_ns = {'__file__': _path}
exec(compile(_src.replace(_old, repr(os.path.join(HERE, 'fix_6_01.xacro'))), _path, 'exec'), _ns)
generate_launch_description = _ns['generate_launch_description']
