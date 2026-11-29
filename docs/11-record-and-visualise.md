# 11. Record and visualise (optional video appendix)

| | |
|---|---|
| Goal | Record one mission to a bag with one command and render the dashboard video from the bag alone. Optional: no later chapter needs it. Scoring a bag is core and is taught in [chapter 9](09-state-estimation.md), Task 4.2. |
| Time | 1 h, optional (most of it waiting for the mission and the render) |
| Before you start | [Chapter 9](09-state-estimation.md), Task 4.2, which explains the numbers. |
| You will learn | why the video is rendered from a bag and not from the live simulator; which topics the recording holds; what each dashboard panel is drawn from. |

The stack records to a rosbag and renders the dashboard from the bag. That keeps the simulator out of the rendering path, so the
same run can be re-rendered or re-analysed later.

![Pipeline from run_mission.sh to the bag, then to bag_metrics.py, render_dashboard.py and export_run.py and their outputs](img/c09-ch11-pipeline.png)
*One recording feeds three offline tools; the topic count is from `scripts/record_bag.sh`, the size and render time are run w2's (Task 1.1, Task 2.1).*

## Task 1: Record and score a mission

### 1.1 Run the mission script

Objective: a fresh stack, a bag and a drive from A to B in one command.

```bash
scripts/run_mission.sh bags/run1      # fresh stack, record, drive A to B, stop (about 3 minutes)
```

Every output in this task comes from run w2, recorded with `scripts/run_mission.sh bags/w2`. Its last line, from
`site/evidence/missions.txt`:

```
RESULT SUCCEEDED  sim_time 54.8 s  ground-truth final error 0.22 m  final pos (3.79, 2.95)
```

The script starts its recorder with `setsid`, so the recorder leads its own process group, and at the end it stops only that group
(`kill -INT -- -"$REC"`). A recording you run beside it in another terminal keeps running.

The bag is MCAP with zstd chunk compression. Topics are listed in `scripts/record_bag.sh`; the timestamps that matter are in the
message headers (simulation time).

```bash
ros2 bag info bags/w2 | grep -E "Bag size|Duration|Messages"      # bags/run1 for your own run
```

```
Bag size:          660.7 MiB
Duration:          97.397691864s
Messages:          54541
```

`Duration` is wall-clock time, from the recorder's start to its stop. The `/clock` messages in the same bag span 63.5 s of
simulated time, so the recording took 10.4 MiB per simulated second, close to the 10.5 MiB in the header of `record_bag.sh`.
Per wall-clock second it was 6.8 MiB, a figure that changes with the real-time factor.

Check: `RESULT SUCCEEDED`, and `ros2 bag info` lists the 18 topics of `record_bag.sh`.

### 1.2 Score it

Objective: the ATE, RPE and AMCL numbers for this run.

```bash
python3 src/go2_nav_sim/scripts/bag_metrics.py bags/run1 --json results/run1.json
```

The output, its definitions and a comparison with the three reference runs are in
[chapter 9, Task 4.2](09-state-estimation.md#42-from-a-bag-for-a-whole-mission).

Check: `goal_error_m` close to the 0.25 m `goal_tolerance_m`. Above it means AMCL was off when Nav2 stopped, as in run w3
(0.34 m, [chapter 9](09-state-estimation.md#42-from-a-bag-for-a-whole-mission)).

## Task 2: Render the video

### 2.1 Render the dashboard from the bag

Objective: a 1080p video and a still, with no simulator running.

```bash
python3 src/go2_nav_sim/scripts/render_dashboard.py bags/run1 videos/run1.mp4 --cards --still videos/run1.png
```

The script ends with a `wrote videos/run1.mp4: <n> frames` line. Run w2's video, `media/go2_a2b_dashboard.mp4`, was rendered
this way from `bags/w2`:

```bash
ffprobe -v error -select_streams v:0 -show_entries stream=nb_frames,r_frame_rate,duration -of default=nw=1 media/go2_a2b_dashboard.mp4
```

```
r_frame_rate=15/1
duration=103.466667
nb_frames=1552
```

`--cards` adds a 2.5 s title card (37 frames) and a 4 s closing card (60 frames). The other 1455 frames, 97.0 s at 15 fps, step
through the bag from the first moment that has ground truth, a camera image and a lidar cloud; the bag's `Duration` is 97.4 s.
The render took about three minutes on an idle machine. Fonts are Roboto and DejaVu Sans Mono if present, with a fallback.

![Dashboard with each panel numbered and labelled with the topic it is drawn from](img/c09-ch11-dashboard.png)
*The dashboard still of run w2 (`docs/img/dashboard.png`), each panel labelled with the topics `render_dashboard.py` draws it from.*

Panels: the external camera, the onboard RGB image, depth in a turbo colour map with its range, a perspective view of the current
lidar sweep coloured by height, the map with the plan, the lidar scan and both trajectories, run metrics, and the IMU over the last
eight seconds. `--cards` adds a title card and a closing card with the run summary. The metrics panel uses ground truth and says
so.

<video controls muted playsinline src="../media/c09-ch11-dashboard.mp4"></video>

*Twelve seconds of the run w2 video (`media/go2_a2b_dashboard.mp4`, scaled to 1280 × 720) in the middle of the mission.*

Check: `ffprobe -v error -show_entries stream=width,height -of csv=p=0 videos/run1.mp4` prints `1920,1080`, and the still shows
the robot between A and B.

## Derivations behind the numbers

### The size of a bag

Each topic $k$ adds its rate times its message size for every second recorded, and the storage divides the sum by a
compression ratio $c$:

$$
B = \frac{T}{c}\sum_k f_k\,s_k .
$$

An image's size is its pixel count times the bytes per pixel: `rgb8` at 640 × 360 is $640\cdot 360\cdot 3 = 691{,}200$ B, and
`32FC1` depth $640\cdot 360\cdot 4 = 921{,}600$ B. I read every message of `bags/w2` with `rosbag2_py` and summed the serialized
sizes per topic; the largest six:

| Topic | Messages | Serialized | Per message | Share |
|---|---|---|---|---|
| `/spectator/cam/image_raw` | 405 | 600.7 MiB | 1555.3 kB | 28.7 % |
| `/camera/depth/image_raw` | 584 | 513.3 MiB | 921.7 kB | 24.5 % |
| `/camera/image_raw` | 628 | 414.0 MiB | 691.3 kB | 19.8 % |
| `/chase/cam/image_raw` | 620 | 408.7 MiB | 691.3 kB | 19.5 % |
| `/lidar/points` | 635 | 122.5 MiB | 202.2 kB | 5.8 % |
| `/tf` | 22819 | 19.6 MiB | 0.9 kB | 0.9 % |

The 54,541 messages sum to 2094.2 MiB, and `du -sb bags/w2` gives 692,763,287 bytes (660.7 MiB), so zstd chunk compression
gave $c = 3.17$. Per simulated second that is $2094.2/63.5 = 33.0$ MiB raw and 10.4 MiB on disk, the figure in Task 1.1. The
four cameras are 92.5 % of the raw bytes, and the two that only the video uses (spectator and chase) 48.2 %. The three topics of
the Exercise below are 4.5 MiB serialized for the whole run.

The counts check the rates: $6293/63.5 = 99.1$ Hz for `/imu/data`, $3171/63.5 = 49.9$ Hz for `/odom_gt` and 10.0 Hz for
`/lidar/points`, all nominal, but 9.9 Hz for the RGB image, 9.2 Hz for depth and 6.4 Hz for the spectator camera against
10 Hz asked for. The rendered cameras fell behind in that run; the physics did not.

### The frames of the video

At $f_v = 15$ fps the bag part of the video has $15 \cdot 97.0 = 1455$ frames. `--cards` adds $\lfloor 15\cdot 2.5\rfloor = 37$
and $15\cdot 4 = 60$, which gives the 1552 frames `ffprobe` counted.

### What holding a pose between updates costs

AMCL publishes a pose only when the robot has moved enough, so a comparison at every ground-truth sample has to hold the last
pose. If a pose is updated every $s$ metres of travel and held in between, its error grows from 0 to $s$ and starts again, and
the RMS of that sawtooth is

$$
\sqrt{\frac1s\int_0^s x^2\,dx} = \frac{s}{\sqrt3}.
$$

Run w2 had 171 AMCL updates over 11.6 m, 6.8 cm apart on average, so holding adds $6.8/\sqrt3 = 3.9$ cm. Added in quadrature
to the 12.0 cm at the updates this gives $\sqrt{12.0^2 + 3.9^2} = 12.6$ cm, against the 13.1 cm the held comparison measured
(the pairing figure in [chapter 9](09-state-estimation.md#42-from-a-bag-for-a-whole-mission)). The two errors are not
independent, so read this as a check of size. It is why `bag_metrics.py` compares AMCL only at its own stamps.

## Pitfalls and checks

- Time: `Duration` in `ros2 bag info` is wall clock, header stamps are simulated time. Divide counts by the `/clock` span
  (63.5 s for w2), not by `Duration` (97.4 s), or every rate reads 35 % low.
- Replay: nodes with `use_sim_time:=true` wait for `/clock`. `ros2 bag play` publishes it only with `--clock`; without it they
  never see time move.
- Storage: `-s mcap`, or Humble writes SQLite and `bag_metrics.py` cannot open the bag.
- Disk: at 10.4 MiB per simulated second a 10 min mission needs about 6.1 GiB. For an analysis bag, leave out the spectator and
  chase cameras.
- Stopping: stop the recorder with SIGINT (Ctrl-C, or `kill -INT` as `run_mission.sh` does) so it closes the file itself.
- A healthy video starts with the ground-truth and odometry paths on top of each other at A, fills the map panel as the robot
  walks, and keeps every panel moving. A panel that freezes or stays empty means its topic is missing or sparse in the bag:
  compare the counts of `ros2 bag info` with rate times the `/clock` span, as above.

## Exercise

You only want the numbers of chapter 9, Task 4.2, not the video. Record the smallest bag that `bag_metrics.py` can score.

Answer: `bag_metrics.py` reads only `/odom`, `/odom_gt` and `/amcl_pose` (the topic filter in its `main()`), and it opens the bag
as MCAP. So

```bash
ros2 bag record -s mcap -o bags/small /odom /odom_gt /amcl_pose
```

is enough. Without `-s mcap` the recorder writes SQLite on Humble and `bag_metrics.py` cannot open it.

## Go deeper

- [Module 18 · ROS 2 system integration](../modules/m18_ros2/README.md): section
  [10](../modules/m18_ros2/README.md#10-bags-record-once-replay-on-simulated-time) records the MuJoCo bridge, replays it at 1×
  and 2× on simulated time and measures the `--clock` pitfall, and section
  [2](../modules/m18_ros2/README.md#2-which-instant-a-message-describes) says which instant a stamp describes, which decides how
  to pair messages offline.
- [Module 11](../modules/m11_estimation/README.md#scoring-ate-with-umeyama-alignment-rpe) derives ATE with Umeyama alignment and
  RPE, the numbers `bag_metrics.py` prints.
- [Module 17 · System validation](../modules/m17_validation/README.md) on how many recorded runs a claim needs: Wilson intervals
  for success rates and paired tests for comparing two settings on the same seeds.

## Further reading

- Frey et al., "GrandTour": 49 ANYmal-D missions with lidar, cameras and proprioception against RTK-GNSS and total-station reference trajectories, used to benchmark 63 open-source estimators under one protocol: https://arxiv.org/abs/2602.18164
- Yang et al., "Cerberus": visual-inertial-leg odometry with bags from a Unitree A1 (260 m) and a Go1 (350 m) that include joint encoders and contact sensors: https://arxiv.org/abs/2209.07654

Next: [12. Troubleshooting](12-troubleshooting.md)
