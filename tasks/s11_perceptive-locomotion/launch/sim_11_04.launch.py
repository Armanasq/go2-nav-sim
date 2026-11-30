"""sim_s11.launch.py (same arguments) with the robot built from fix_11_04.xacro: only the robot description path is swapped."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
_path = os.path.join(HERE, 'sim_s11.launch.py')
_old = "os.path.join(me, 'urdf/go2_nav.xacro')"
_src = open(_path).read()
assert _src.count(_old) == 1, f'{_path} changed: robot description path not found'
_ns = {'__file__': _path}
exec(compile(_src.replace(_old, repr(os.path.join(HERE, 'fix_11_04.xacro'))), _path, 'exec'), _ns)
generate_launch_description = _ns['generate_launch_description']
