# 2. Prerequisites

| | |
|---|---|
| Goal | A machine with Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11 and every package the stack loads, each version checked. |
| Time | 0.5 h of work, plus the download time of the packages. Chapters 2 and 3 together: 2 h. |
| Before you start | Ubuntu 22.04 with ROS 2 Humble installed from the ROS apt repository (`ros-humble-desktop`), and sudo for apt. On any other Linux host: Docker, and task 2.4 instead of 2.1 to 2.3. The image build and running the stack in the container are untested on the test machine; only the `docker run` line with the base image was tried. |
| You will learn | which packages the stack needs and why; how to check a version; how to get the same packages in a dev container with RViz on your desktop; the two environment settings that `env.sh` makes and what fails without them. |

Tested on Ubuntu 22.04.5 with ROS 2 Humble and Gazebo 11.10.2, on a laptop with an RTX 4090 and 32 threads. The stack ran at
1.0x real time there when nothing else was running. A discrete GPU is not required, but three cameras (RGB-D, chase and
spectator) and a 16-beam GPU lidar are slow on integrated graphics.

Gazebo Classic 11 reached end of life on 31 January 2025 and is not available for ROS 2 Jazzy. It still installs and works on
Humble, which is why this course uses it, but it receives no fixes. The current pairing is ROS 2 Jazzy with Gazebo Harmonic;
porting to it is on the roadmap (module 03). The algorithms, configurations and evaluation here do not depend on the simulator.

![Software layers: Ubuntu 22.04, ROS 2 Humble with Cyclone DDS, Gazebo Classic 11, the apt packages by role, and this repository on top](img/c00-02-software-stack.png)

*What this chapter installs, bottom to top, with the apt packages grouped by the part of the stack that uses them. Dashed: the current pairing, not used here.*

## Task 1: Check the machine

### 1.1 Read the operating system and the hardware

Objective: confirm the OS and that the machine is large enough before installing anything.

```bash
lsb_release -ds; nproc; free -g | head -2; df -h . | tail -1
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader   # only on NVIDIA machines
```

```
Ubuntu 22.04.5 LTS
32
               total        used        free      shared  buff/cache   available
Mem:              62          31           3           3          28          27
/dev/nvme1n1p2  1.9T  1.5T  281G  85% /
NVIDIA GeForce RTX 4090 Laptop GPU, 580.196.07
```

The cameras and the GPU lidar need an OpenGL context, so the machine needs a display (a desktop session, or a virtual one such
as Xvfb; only a desktop session was tested). Gazebo itself runs without a window.

Check: Ubuntu 22.04; 8 or more threads from `nproc`; about 5 GiB free plus 0.7 GiB per simulated minute you plan to record
([chapter 0](00-overview.md), task 2.2, has the measured bag size).

## Task 2: Install the packages

### 2.1 Install from apt

Objective: get every ROS package the launch files load.

```bash
sudo apt install \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-pointcloud-to-laserscan ros-humble-tf2-sensor-msgs ros-humble-xacro \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2-storage-mcap ros-humble-rosbag2-compression-zstd \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-opencv python3-pil ffmpeg git
```

Without sudo, skip `ros-humble-gazebo-ros-pkgs`; `scripts/setup.sh` downloads the three packages that carry the Gazebo sensor
plugins with `apt-get download` and unpacks them into `overlay/`. Everything else in the list must already be installed.

Check: apt ends without an `E:` line.

### 2.2 Check the versions

Objective: see one installed version per package, so a missing one shows up now and not as a launch error later.

```bash
source /opt/ros/humble/setup.bash
gzserver --version | head -1
dpkg-query -W -f='${Package} ${Version}\n' \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-pointcloud-to-laserscan ros-humble-tf2-sensor-msgs ros-humble-xacro ros-humble-gazebo-ros \
  ros-humble-gazebo-ros2-control ros-humble-controller-manager ros-humble-joint-state-broadcaster \
  ros-humble-joint-trajectory-controller ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2-storage-mcap \
  ros-humble-rosbag2-compression-zstd python3-colcon-common-extensions python3-scipy python3-opencv
python3 -c "import rosbag2_py, scipy, cv2, PIL; print('python ok')"
```

```
Gazebo multi-robot simulator, version 11.10.2
python3-colcon-common-extensions 0.3.0-100
python3-opencv 4.5.4+dfsg-9ubuntu4
python3-scipy 1.8.0-1exp2ubuntu1
ros-humble-controller-manager 2.54.4-1jammy.20261110.114722
ros-humble-gazebo-ros 3.9.0-1jammy.20261110.093533
ros-humble-gazebo-ros2-control 0.4.10-1jammy.20261110.115950
ros-humble-joint-state-broadcaster 2.54.1-1jammy.20261110.120247
ros-humble-joint-trajectory-controller 2.54.1-1jammy.20261110.120319
ros-humble-nav2-bringup 1.1.20-1jammy.20261110.143749
ros-humble-navigation2 1.1.20-1jammy.20261110.141012
ros-humble-pointcloud-to-laserscan 2.0.1-3jammy.20261110.105208
ros-humble-rmw-cyclonedds-cpp 1.3.6-1jammy.20261105.210505
ros-humble-robot-localization 3.5.5-1jammy.20261110.114902
ros-humble-rosbag2-compression-zstd 0.15.17-1jammy.20261110.123753
ros-humble-rosbag2-storage-mcap 0.15.17-1jammy.20261110.121520
ros-humble-slam-toolbox 2.6.10-1jammy.20261110.140327
ros-humble-tf2-sensor-msgs 0.25.24-1jammy.20261110.103310
ros-humble-xacro 2.1.1-1jammy.20261031.125215
python ok
```

Common mistakes: `dpkg-query: no packages found matching ros-humble-...` names the missing package; install it and repeat. The
check lists the ros2_control packages one by one (`controller-manager`, `joint-state-broadcaster`,
`joint-trajectory-controller`), because those are what the launch files load; the machine above has them without the
`ros-humble-ros2-control` and `ros-humble-ros2-controllers` metapackages.

Check: Gazebo 11.x, one line per package, `python ok`. Your version strings will be newer or older; the major and minor
numbers (Nav2 1.1, slam_toolbox 2.6, ros2_control 2.x) are what matter.

### 2.3 Check the sensor plugins

Objective: confirm Gazebo can load the camera, lidar and IMU plugins.

```bash
ls /opt/ros/humble/lib/libgazebo_ros_camera.so 2>/dev/null || echo "not installed: setup.sh will unpack it into overlay/"
```

On the test machine:

```
not installed: setup.sh will unpack it into overlay/
```

Check: either the path or the message. Both work; [chapter 3](03-install-and-first-run.md), task 1, handles the second case.

### 2.4 Or use the dev container

Objective: get the same packages on any Linux host with Docker, and open RViz from inside the container.

The image build and running the stack in the container are untested on the test machine; only the `docker run` line with the
base image was tried. Building the image downloads the apt packages, which was not done there.

`.devcontainer/Dockerfile` starts from `osrf/ros:humble-desktop-full-jammy` (ROS 2 Humble, Gazebo 11 and RViz) and installs
the apt list of 2.1. It adds a user `dev` with your user and group ID, so that files the build writes into the repository
belong to you. Build the image once, from the clone of [chapter 0](00-overview.md), task 1.1:

```bash
cd go2-nav-sim
docker build -t go2-nav-sim --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) .devcontainer
```

Start a shell in it. The repository is mounted, so the build and the bags stay on the host. RViz draws on your desktop
through the X socket, your X cookie and `/dev/dri`; `--net=host` lets the cookie match and keeps DDS on the host's loopback.
`XAUTHORITY` is unset on some X11 sessions, which keep the cookie in `~/.Xauthority`; the line falls back to that file, because
with an empty value docker stops with `invalid spec: :/tmp/.Xauthority:ro: empty section between colons`:

```bash
docker run --rm -it --net=host --device /dev/dri \
  -e DISPLAY -e XAUTHORITY=/tmp/.Xauthority \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v "${XAUTHORITY:-$HOME/.Xauthority}":/tmp/.Xauthority:ro \
  -v "$PWD":/home/dev/go2-nav-sim go2-nav-sim bash
```

`.devcontainer/devcontainer.json` holds the same settings for an editor that opens dev containers, with two differences: it
builds with `USER_UID` and `USER_GID` fixed at 1000 instead of your IDs (check yours with `id -u; id -g` and change the two
values if they differ), and it mounts `${localEnv:XAUTHORITY}` without the fallback, so it needs `XAUTHORITY` set.

Inside the container:

```bash
rviz2
```

The output below and the Check come from the base image `osrf/ros:humble-desktop-full-jammy`, not from the `go2-nav-sim`
image: on the test machine the `docker run` line above was run with the base image in place of `go2-nav-sim` and
`--user $(id -u):$(id -g) -e HOME=/tmp` added, because the base image has no `dev` user.

```
QStandardPaths: XDG_RUNTIME_DIR not set, defaulting to '/tmp/runtime-'
[INFO] [...] [rviz2]: Stereo is NOT SUPPORTED
[INFO] [...] [rviz2]: OpenGl version: 4.6 (GLSL 4.6)
[INFO] [...] [rviz2]: Stereo is NOT SUPPORTED
```

Common mistakes: in one of five starts on the test machine, rviz2 stopped with
`Unable to create the rendering window after 100 tries` after repeated `Window with name 'OgreWindow(0)' already exists`
errors. The next four starts ran without that error.

Check: an empty RViz window opens on your desktop and its status bar says `RViz is ready`. `Global Status` shows `No tf data`
because nothing publishes yet. Close the window, then continue with task 3 and chapter 3 inside the container.

## Task 3: Avoid the two environment traps

### 3.1 See which middleware ROS uses

Objective: confirm that `env.sh` switches ROS from Fast DDS to Cyclone DDS.

Fast DDS drops service replies on a busy machine. Nav2 starts its nodes with lifecycle service calls, and a lost reply aborts
the bring-up. `env.sh` selects Cyclone DDS on the loopback interface. Run this in a new terminal, inside the repository
(cloned in [chapter 0](00-overview.md), task 1.1):

```bash
source /opt/ros/humble/setup.bash
ros2 doctor --report | grep 'middleware name'
source env.sh
ros2 doctor --report | grep 'middleware name'
```

```
middleware name    : rmw_fastrtps_cpp
middleware name    : rmw_cyclonedds_cpp
```

Check: the second line says `rmw_cyclonedds_cpp`. Source `env.sh` in every terminal you open for this course.

### 3.2 Keep a virtualenv out of the build

Objective: make sure the build uses the system Python.

A Python virtualenv on `PATH` breaks the build: `rosidl` imports `em` (empy) from whichever `python3` comes first. The first
line of `env.sh` unsets `VIRTUAL_ENV` and removes the `PATH` entries that contain `/.venv/`.

```bash
source env.sh
which python3
```

```
/usr/bin/python3
```

Common mistakes: the repository's own module environment, `.venv-modules` (from `modules/setup.sh`), does not match `/.venv/`,
so `env.sh` leaves it on `PATH`. With it active, `colcon build` of `champ_msgs` stopped with
`ModuleNotFoundError: No module named 'em'`. Run `deactivate` before `source env.sh`.

![Two panels: a virtualenv python shadowing the system python during the build, and a lifecycle service reply lost under Fast DDS](img/c00-02-env-traps.png)

*How each trap fails and the `env.sh` line that prevents it. The error messages are the ones listed in [chapter 12](12-troubleshooting.md).*

Check: `/usr/bin/python3`.

## Exercise

`ros2 doctor` showed `rmw_fastrtps_cpp` before `source env.sh`, although no line in your shell set it. Where does that value come
from, and which two variables does `env.sh` set to change it?

Answer: ROS 2 Humble uses Fast DDS when `RMW_IMPLEMENTATION` is unset. `env.sh` sets
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `CYCLONEDDS_URI=file://<repository>/config/cyclonedds.xml`, which keeps Cyclone on
the loopback interface. Check with `printenv RMW_IMPLEMENTATION CYCLONEDDS_URI`.

## Pitfalls and checks

Most set-up faults print nothing at the moment they happen and show up later as a silent topic or a failed build. Check these
before chapter 3.

- One middleware per graph. Two terminals with different `RMW_IMPLEMENTATION` values do not see each other reliably. On the
  same domain as a running simulator I ran `ros2 topic list --no-daemon` twice: 54 topics with `env.sh` (Cyclone DDS on
  loopback, from `config/cyclonedds.xml`), 2 topics after `unset RMW_IMPLEMENTATION`, which
  falls back to Fast DDS. Nothing warned.
- One domain per stack. `env.sh` sets `ROS_DOMAIN_ID` to 42 and `GAZEBO_MASTER_URI` to port 11345 only when they are unset.
  For a second stack on the same machine, export both before `source env.sh`; I ran chapter 7's checks that way with
  `ROS_DOMAIN_ID=91` and `GAZEBO_MASTER_URI=http://localhost:11391`.
- A virtualenv on `PATH` breaks `colcon build` (3.2). `which python3` must print `/usr/bin/python3` in the build terminal.
- Versions are checked package by package (2.2), because the launch files load `controller-manager`,
  `joint-state-broadcaster` and `joint-trajectory-controller`, not the metapackages.

Quick checks, in one terminal after `source env.sh`:

```bash
printenv ROS_DOMAIN_ID RMW_IMPLEMENTATION GAZEBO_MASTER_URI
ros2 doctor --report | grep -E 'middleware name|distribution name'
which python3
```

On the test machine, with the domain and port of the second stack set first:

```
91
rmw_cyclonedds_cpp
http://localhost:11391
middleware name    : rmw_cyclonedds_cpp
distribution name      : humble
/usr/bin/python3
```

## Go deeper

- [Module 03, simulation](../modules/m03_simulation/README.md): what the simulator integrates in each step, and how its soft
  contact and the time step interact. [Module 18](../modules/m18_ros2/README.md#1-holding-250-hz-schedules-and-the-real-time-factor)
  measures why the real-time factor falls below 1 when the loop shares a core.
- [Module 18, real-time scheduling](../modules/m18_ros2/README.md#11-real-time-scheduling): what `SCHED_FIFO` and core pinning
  change for a 250 Hz loop, and that this user may not set `SCHED_FIFO`.
- The modules use their own Python environment, `.venv-modules` from `modules/setup.sh`, kept apart from the ROS build
  (3.2); [the module index](../modules/README.md) has the commands.

## Further reading

- Gazebo, "Installing Gazebo with ROS": https://gazebosim.org/docs/latest/ros_installation/
- ROS 2 documentation (humble), `How-To-Guides/Setup-ROS-2-with-VSCode-and-Docker-Container.rst` in `ros2/ros2_documentation`:
  the editor side of the dev container in 2.4.
- `unitreerobotics/unitree_ros2`, `.devcontainer/`: how the Go2's own ROS 2 package sets up its build container.

Next: [3. Install and first run](03-install-and-first-run.md)
