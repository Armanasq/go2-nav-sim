A full `run.py all` on 2026-11-29 06:19 to 06:41 (ROS domain 94, a copy of this stage with the code of that day, load average
8 to 15). 9.01 raised in scoring (9.01_raised.json): the map saved from the ground-truth-odometry run had no occupied cell
and mapcmp.scores failed on the empty set; run.py wrote 9.01 as failed and went on with 9.02 to 9.11, as it should.
9.01_scored.json scores the same two logs with the scorer that handles an empty map (map_empty, fit_failed, zeros); the
third 9.01 run (no scan matching) never ran. The other files are run.py's own results of that run.
