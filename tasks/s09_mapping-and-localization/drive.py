#!/usr/bin/env python3
"""Walk the route of a stage-9 world with project 7's explorer (projects/p07_build-a-map/explore.py), unchanged.
usage: /usr/bin/python3 drive.py <world> [--name NAME] [--steer slam|odom] [--legs N]
explore.py steers on TF map -> base_footprint, which is slam_toolbox's pose in mapping mode and AMCL's in localisation mode.
Only its route and output folder are swapped: the waypoints come from worlds/make_worlds.py, the log goes to
results/runs/NAME.csv (default: the world name). --legs N walks only the first N waypoints."""
import argparse, pathlib, sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE / 'worlds'), str(HERE.parents[1] / 'projects/p07_build-a-map')]
import make_worlds  # noqa: E402
import explore  # noqa: E402

ap = argparse.ArgumentParser(usage=__doc__)
ap.add_argument('world', choices=make_worlds.WORLDS)
ap.add_argument('--name'); ap.add_argument('--steer', default='slam'); ap.add_argument('--legs', type=int)
a = ap.parse_args()
route = make_worlds.WORLDS[a.world]['route'][:a.legs]
explore.route.WAYPOINTS[:] = route            # legs() and the log read this list object
explore.HERE = HERE                           # explore writes HERE/results/<--name>.csv
sys.argv = [sys.argv[0], '--name', 'runs/' + (a.name or a.world), '--steer', a.steer]
explore.main()
