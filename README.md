# libsurvive_ros2
**A Steam-free driver for republishing Lighthouse 1.0 and 2.0 pose and sensor data to ROS2**

[![CI Status](https://circleci.com/gh/asymingt/libsurvive_ros2.svg?style=svg)](https://app.circleci.com/pipelines/github/asymingt/libsurvive_ros2)

This is a lightweight ROS2 wrapper around the [libsurvive](https://github.com/cntools/libsurvive) project, which provides a set of drivers for 6DoF rigid body tracking using SteamVR 1.0 and 2.0 hardware. It also listens for inertial, button, configuration and device connection events, and forwards these to various topics.

This hardware is particularly useful to robotics projects, because it provides a cost effective method of obtaining ground truth with a positional accuracy typically in the sub-centimeter, sub-degree range. The final accuracy of course depends on the tracking volume, base station number and placement and level of occlusion, as well as calibration quality.

The driver in this repo is largely based on the ROS1 driver [here](https://github.com/cntools/libsurvive/tree/master/tools/ros_publisher). It has been migrated to ROS2, and refactored slightly -- we use a thread to manage the blocking interaction with libsurvive, so that it doesn't lock the ROS2 callback queue and prevent messages from propagating correctly.

When you build this code `cmake` will checkout and build the latest stable release of `libsurvive` and link against this library for you. This is to avoid having to discover it through pkg-config, and ensures that you are using a version that has been tested and is known to work well with ROS2.

Progress:

- [x] code ported
- [x] documentation added
- [x] foxglove example
- [x] test imu callback
- [x] test connect callback
- [x] fix timestamp errors
- [x] fix button callback (only works on Tracker 2.0 wirelessly via watchman)
- [x] add linting checks (nice to have)
- [ ] add unit tests
- [ ] fix composable node (not a functional blocker right now)
- [ ] convert to lifecycle node (nice to have)
- [ ] add circlce, mergify and dependebot integration

# Installation instructions

This has only been tested on Ubuntu 22.04 and ROS Humble, although its fairly likely to work correctly with other distributions too. Pull requests are welcome if it does not!

Before you do anything, you will need to install these udev rules and reload the subsystem.

```
sudo curl -fsSL https://raw.githubusercontent.com/cntools/libsurvive/master/useful_files/81-vive.rules \
    -o /etc/udev/rules.d/81-vive.rules
sudo udevadm control --reload-rules && udevadm trigger
```

You can now choose to build the driver natively or in a container. The benefit of launching it within a container is that it won't interfere with any pre-existing ROS installation on your machine. However, you will need docker-ce and the compose plugin for things to work.

## Devcontainer build and test (easiest for development)

You can open this project as a [Visual Studio Code Devcontainer](https://code.visualstudio.com/docs/devcontainers/containers). It will then prompt you for a target ROS distribution in the drop-down menu at the top of the IDE. When you select your desired distribution, the devcontainer engine will build a container for this ROS distribution, install our project dependencies, and compile the code. You can just open up a terminal and run:

```sh
ros@0d81683baf55:~/ros2_ws$ ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py 
[INFO] [launch]: All log files can be found below /home/ros/.ros/log/2025-06-06-17-17-41-207302-0d81683baf55-2267
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [libsurvive_ros2_node-1]: process started with pid [2304]
[libsurvive_ros2_node-1] Info: Loaded drivers: GlobalSceneSolver, HTCVive
[libsurvive_ros2_node-1] [INFO] [1749230261.309788197] [libsurvive.libsurvive_ros2_node]: Start listening for events..
[libsurvive_ros2_node-1] [INFO] [1749230261.309834518] [libsurvive.libsurvive_ros2_node]: Cleaning up.
```

Volume binding of the source tree happens with the correct permission. So, if you edit the source code in the container folder `/home/ros/ros2_ws/src/libsurvive_ros2` your changes will propagate to your host folder, where you can eventually push them upstream. It is also possible to use git within the container, but this is more complicated and not recommended.

## Containerized build and test (easiest and recommended)

Install docker and docker-compose: https://docs.docker.com/engine/install/ubuntu/

```sh
$ docker compose build
$ docker compose run libsurvive_ros2 colcon test
```

This will checkout a lightweight ROS2 rolling container, augment it with a few system dependencies, checkout and build the code and drop you into a bash shell as user `ros` at the home directory `/home/ros/ros2_ws/src`. If you'd rather build and test for ROS2 Foxy on arm64, as an example, you'd do this:

```sh
$ docker compose build --build-arg ARCH=arm64 --build-arg ROS_DISTRO=foxy
$ docker compose run libsurvive_ros2 colcon test  # optional, to test the package
```

Note that if you are building on a different architecture than the host you must follow the docker/QEMU installation instructions here before running the command above. Here is a link to a document outlining how this is done: https://docs.nvidia.com/datacenter/cloud-native/playground/x-arch.html

## Native build and test (not recommended)

You'll need ROS2 installed: https://docs.ros.org/en/humble/Installation.html

You'll also need to follow the instructions here: 

```sh
sudo apt-get install build-essential \
    cmake \
    freeglut3-dev \
    liblapacke-dev \
    libopenblas-dev \
    libpcap-dev \
    libusb-1.0-0-dev \
    libx11-dev \
    zlib1g-dev
```

Finally source ROS2, create a workspace, checkout, compile and test:

```sh
$ mkdir ~/ros2_ws/src
$ cd  ~/ros2_ws/src
$ git clone https://github.com/asymingt/libsurvive_ros2.git
$ cd ..
$ rosdep update
$ rosdep install --from-paths src --ignore-src -r -y
$ colcon build
$ colcon test  # optional, to test the package
$ source install/setup.bash
```

# Running the code

To run the driver on containerized installations do the following:

```sh
$ docker compose up
```

Alternatively, to run the driver on native installations run the following:

```sh
$ ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py rosbridge:=true
```

`libsurvive_ros2.launch.py` takes these launch arguments:

- `calibration = string (default: '~/.config/libsurvive/lighthouse_calibration.json')` : The locked base station calibration to run against. It is copied to a runtime file first, so a session can never overwrite it. Without this file the driver falls back to libsurvive's defaults, which keep re-solving the base stations while it runs.
- `calibrate = boolean (default: false)` : Solve base station poses into `calibration` instead of running against it. Prefer the `calibrate_lighthouses` script -- see [Base station calibration](#base-station-calibration).
- `refine = boolean (default: false)` : With `calibrate:=true`, start from the stored poses instead of solving from scratch.
- `verbosity = int (default: 10)` : libsurvive log level while calibrating.
- `filter_profile = string (default: 'default')` : Filter tuning applied when running against a locked calibration: `default` keeps libsurvive's own settings, `high_vibration` applies the tuning in [Filter tuning](#filter-tuning).
- `driver_extra_args = string (default: '')` : Extra libsurvive flags appended when running against a locked calibration (never while calibrating), after the filter profile.
- `namespace = string (default: 'libsurvive')` : Namespace for the IMU, velocity, joy and cfg topics.
- `tf_remap = boolean (default: false)` : Also move `/tf` and `/tf_static` under `namespace`. `tf2_ros`'s broadcasters always publish to the global topics regardless of the node's namespace; turn this on for a namespaced tf tree, e.g. to run several drivers side by side. [`libsurvive_ros2_frames.launch.py`](#tracker-frames-on-the-robot) always turns it on.
- `velocity_topic = string (default: 'velocity')` : Topic for the per-tracker velocity.
- `record = boolean (default: false)` : Record `/tf` and `/tf_static` (or their namespaced equivalents) to `libsurvive_<namespace>.bag` in the ROS 2 log directory of this launch.
- `foxbridge = boolean (default: false)` : Start a `foxglove_bridge` on port 8765.
- `rosbridge = boolean (default: false)` : Start a `rosbridge_server` and `rosapi` on port 9090.
- `composable = boolean (default: false)` : Load the component version of the driver into a container, for zero-copy IPC with other composable nodes.

# Base station calibration

Base station poses define the `libsurvive_world` frame. By default libsurvive keeps refining
them at runtime with its global scene solver, and every correction moves the world frame:
corrections under 1 cm are applied at once (`lighthouse-max-update`, default 0.01 m). With
rigidly mounted trackers this shows up as the pose jumping although nothing moved, mostly when
the robot stops, because scenes are only captured while a tracker stands still.

This package therefore runs with base station re-solving disabled (`--disable-calibrate`),
against a calibration you produce once. Upstream libsurvive has a second path that unlocks a
station even then: when it re-decodes a station's OOTX broadcast during a run, a one-count
jitter in the station's accelerometer reading counts as "moved" and clears the locked pose.
The build applies [`patches/keep-locked-lighthouse-on-ootx.patch`](patches/README.md) to close
that path; the driver then logs `OOTX refreshed ... keeping its pose` instead.

```sh
$ ros2 run libsurvive_ros2 calibrate_lighthouses
```

The live script is what you use the very first time, when no station identities are known yet.
Once you have any calibration, prefer [calibrating from a recording](#calibrating-from-a-recording):
the first global solve of a live run is made from the few scenes available at that moment and
can settle in a wrong minimum, especially when each tracker sees only two stations, and every
later solve then starts from there. `--refine` starts from the installed poses instead.

The script launches the driver in calibration mode against a scratch file, leaving the installed
calibration untouched until a new one passes, and shows the convergence per base station. Expect
no tracker poses for the first minutes: nothing is solvable until every base station has been
identified from its OOTX broadcast and the first global solve has run. Watch the `acquired`
counter instead:

```
  elapsed   124s   scenes 18   solves 6    acquired 4   failures 0

  LH   id          ch  set  pos sigma x/y/z [mm]   rot sigma x/y/z [mrad]  drift [mm]
  ----------------------------------------------------------------------------------
  0    1144028842  0   Y       3.8    9.9    4.2     3.4   6.1   3.5           0.4
  1    37119882    1   Y      32.1   27.0   45.7    14.0   9.9   8.5           6.1 !
```

Move the trackers across the whole workspace including the corners and at different heights,
pausing a few seconds at each spot: libsurvive only captures a scene for a tracker that has been
still for about 0.3 s, at most one every 3 s per tracker. Press ENTER when done.

The script then either installs the result as the locked calibration or rejects it and says
which station failed and why. A station passes when it is identified (OOTX), solved, has moved
less than `--max-drift-mm` (default 5 mm) over a full `--stable-window` (default 60 s), and the
solver's fit residual is below `--max-residual`. The drift check includes the poses saved when
the driver shuts down, so the file that gets installed is the one that was checked.
`--max-sigma-mm` (default 150 mm) only catches a diverged solve; it is not an accuracy target.
On success the script pins `reference-basestation` in the installed file, so the world frame
stays anchored to the same station in later sessions. That is the station the solver held fixed
during this calibration, if it reported one; otherwise it is the station with the smallest
position variance. The previous calibration is copied to the archive and replaced in one rename,
so it is never missing. `--working` and `--calibration` must be different files. `--help` lists
the remaining options.

Calibration mode disables libsurvive's automatic floor detection, so the world Z origin comes
from the solve rather than from the lowest position a tracker reached. Expect a Z offset
relative to calibrations made without this package.

# Calibrating from a recording

Calibrating offline from a raw recording is repeatable, can be scored on data the solver never
saw, and never leaves the robot without a calibration:

```sh
$ ros2 run libsurvive_ros2 record_session --profile calib --stops 12
$ ros2 run libsurvive_ros2 calibrate_from_recording ~/bags/libsurvive_<stamp> \
    --pair <SERIAL_A> <SERIAL_B>
$ ros2 run libsurvive_ros2 calibrate_from_recording ~/bags/libsurvive_<stamp> \
    --pair <SERIAL_A> <SERIAL_B> --install
```

`--pair` names two trackers bolted to the same rigid body; the calibration is scored on their
distance. `record_session` records the driver's topics by default; add your robot's with
`--topics` and `--topic-regex`, and choose the driver's filter with `--filter-profile`. The
session's manifest stores the flags the driver ran with, and the offline replays reuse them.

The `calib` profile first records a validation part (idle, a lap with stops, return), then
prompts you through the calibration stops: park at a new spot, hold, raise a tracker as high as
you can (on a robot arm: the gripper tracker), hold. A high tracker that sees all base stations
at once is what ties the stations together. The solver takes a scene per tracker at most every
3 s and only once the tracker's light data has changed, so many distinct stops help far more than
long ones. Spread the stops over the whole room, including the edges of each station's field of
view and directly below stations: a station's orientation is only constrained by views far off
its axis.

`calibrate_from_recording` replays the calibration phases through libsurvive's scene solver,
with the station identities taken from the existing calibration (decoding them from the
broadcast takes minutes per station) and the poses solved from scratch. It then replays the
whole recording in locked mode with the candidate and with the installed calibration and scores
both on the distance between the `--pair` trackers, which is physically constant: its spread
across still windows is calibration error. The number that matters is the one on the validation
phases, which the solver never saw. Install only if the candidate is better there, and expect
the world frame to move.

# Seeing where to stand during calibration (RViz)

The scene solver bins each observation by the angle at which a base station saw the tracker, and
the calibration is well constrained once those bins are filled. The bins live in angle space but
you move in room space; this node projects the missing bins back into the room:

```sh
$ ros2 run libsurvive_ros2 calibrate_lighthouses          # terminal 1
$ ros2 run libsurvive_ros2 coverage_viz                   # terminal 2
$ rviz2 -d $(ros2 pkg prefix libsurvive_ros2)/share/libsurvive_ros2/rviz/coverage.rviz
```

It publishes a `MarkerArray` on `/libsurvive_coverage_viz/markers`, one RViz namespace each:

- **`target`** -- the best place to put a tracker next, labelled with the height and how many
  empty bins it would fill, with a line from the tracker that moved last. It disappears once
  every bin is full.
- **`heatmap`** -- the same score across the floor, to plan a route.
- **`cone/<serial>`** -- each base station's geometric field of view, drawn to its floor
  footprint. Green once all its bins are full, orange while any are short.
- **`scenes`** -- a dot wherever the node estimates a scene was captured.
- **`labels`** -- per base station progress, e.g. `LHB-44307EAA  6/10 bins`.

The candidate heights default to `[0.0, 0.75, 1.5, 2.2]` -- floor, table, bench, ladder --
because varying the height constrains the vertical direction. Change them with
`-p heights:="[0.0, 1.0]"`.

Everything here is a client-side estimate built from `/tf`, using the binning rule of
`driver_global_scene_solver.c`; the solver does not report which scenes it actually took.
The field of view ignores occlusion and which way the tracker's sensors face, so the node
over-counts somewhat. The table libsurvive prints when it shuts down (which
`calibrate_lighthouses` shows on failure) is the authority, and the node prints its own estimate
on exit for comparison. The cones are drawn from the calibration being solved, so they move
until it converges.

# Measuring tracking consistency

Trackers bolted to the same rigid body form a constellation whose shape cannot change. How much
the reported shape does change is a measure of tracking error that needs no external reference:

```sh
$ ros2 bag record /tf /tf_static -o accuracy_run     # drive the workspace, pausing at spots
$ ros2 run libsurvive_ros2 measure_accuracy --bag accuracy_run --rigid LHR-AAAA LHR-BBBB LHR-CCCC
```

`--rigid` must list only trackers on one rigid body (e.g. the chassis); a tracker on an arm
would report the arm's motion as error. Without `--rigid` all trackers are assumed rigid, and if
none of the given serials appears the tool stops. Trackers outside `--rigid` are only checked
for jumps.

- **2** rigid trackers detect an error but cannot say which tracker is wrong.
- **3** localise it: a bad tracker changes both distances it is part of.
- **4+** give a per-tracker error, since each tracker can be predicted from the others.

The most useful output is the per-window constellation table, which compares the measured
geometry between parking spots:

```
  constellation measured at each static window [mm]:
     t+[s]         centre     T_A-T_B     T_A-T_C     T_B-T_C
         1  ( +4.5, +0.0)       600.1       575.6       591.1
       100  ( +2.7, -2.0)       600.0       583.0       583.0
      spread across spots:         0.1         7.5         8.0
```

A rigid constellation cannot change shape, so a spread like the 7.5 mm here is tracking error,
in this example specific to `T_C` at the spot x=+4.5. The tool also reports static jitter per
axis, an error map binned by floor position, jumps against a constant-velocity prediction, and
whether jumps coincide with base station poses changing on `/tf_static`.

This measures consistency, not absolute accuracy. Errors common to all trackers cancel out: a
world frame that is shifted, rotated or scaled as a whole is invisible here. Check those against
a physical reference, e.g. park over two floor marks a measured distance apart, or drive along a
straight wall and fit a line. Run this only against a locked calibration; against an
unconverged one it measures the base station uncertainty.

# Filter tuning

libsurvive fuses the light data with the tracker IMU in a Kalman filter with two regimes: while
a tracker counts as stationary it gets a 1 s light window per solve and a zero-velocity update;
while it counts as moving the window shrinks to about 34 ms and the accelerometer drives the
prediction. The IMU alone decides: a single sample with more than 0.03 g of accelerometer change
or 0.075 rad/s of gyro rate counts as moving. Vibration on a robot (fans, motors, tracks) is
above those thresholds, so a mounted tracker can spend most of its time in the noisier moving
regime while standing still.

`filter_profile:=high_vibration` applies these flags on top of libsurvive's defaults:

| Flag | libsurvive default | `high_vibration` | Effect |
|---|---|---|---|
| `--move-threshold-acc` | 0.03 g | 0.12 g | Vibration no longer counts as motion |
| `--move-threshold-gyro` | 0.075 rad/s | 0.2 rad/s | Same, for the gyro |
| `--time-window` | 1613200 ticks (34 ms) | 3226400 (67 ms) | Twice as many sweeps per solve while moving |
| `--imu-acc-variance` | 1e-3 | 3e-3 | Trust the accelerometer a little less |

They were tuned for one robot ([notes](doc/tuning_notes.md)) and are not a general improvement:
with higher motion thresholds, slow smooth motion can be taken for standing still for a moment,
which shows up as short excursions. To tune for your own hardware, record a session (it keeps
the raw libsurvive stream as `session.rec`), replay it offline with different flags, e.g.

```sh
$ ros2 run libsurvive_ros2 libsurvive_replay --playback session.rec --playback-factor 0 \
    -c /abs/path/calibration_copy.json --disable-calibrate 1 <flags> > poses.txt
```

and score each flag set on a rigid tracker pair. Pass `-c` an absolute path (libsurvive resolves
relative paths under `~/.config/libsurvive/`) and a copy of the calibration, since libsurvive
writes its config back on exit. No filter setting helps a tracker that sees only one base
station: its depth is then weakly constrained and it drifts as soon as it accelerates.

# Calibrating where the trackers sit on the robot

For trackers on a robot base and on an arm, the missing piece is the fixed transform from each
tracker to the link it is bolted to. A ruler does not get you there: libsurvive reports the pose
of the tracker's internal origin, which you cannot locate on the housing to better than about a
centimetre, and driving the base only rotates it about one axis, which leaves the height, roll
and pitch of a base tracker unobservable. The arm rotates about several axes, so one arm sweep
calibrates all mounts at once:

```sh
$ ros2 run libsurvive_ros2 calibrate_tracker_mounts \
    --gripper-tracker LHR-CCCC --base-trackers LHR-AAAA LHR-BBBB
```

Park the base with all trackers in view. Move the arm to a pose, hold it for about three
seconds, move on. Rotate the gripper about at least two different axes and vary the reach, not
only the height. Twenty to forty pauses are enough. Press ENTER to solve.

Every pause is one observation: the world positions of all trackers (libsurvive) and the tool
link relative to the base link (forward kinematics). Tracker orientations are not used for the
translations, because they are much less precise than tracker positions, and a full-pose
hand-eye solve (`A·X = Y·B`) multiplies an orientation error by the arm's reach. The script fits
the tracker origins on their links, plus one base pose per park (a stretch during which the base
did not move), to the tracker positions only, and takes the mount rotations afterwards as robust
means of per-pause estimates. The closed-form hand-eye solution (Shah 2013) is only the starting
point.

It prints the mounts as `tracker -> lighthouse/<serial>/<link>` (for `robot_frames.yaml`, one
frame per tracker) and as URDF fixed joints (`link -> tracker`), and writes both to `~/.config/libsurvive/tracker_mounts.yaml`, together
with the checks that tell you whether to trust the result:

- **position residuals** -- measured versus predicted world position of every tracker at every
  pause, with the worst pauses listed. Expect a few mm, limited by the arm's own accuracy.
- **standard deviation of every solved position** -- more than about 10 mm on an axis means the
  poses were too alike (e.g. only the height varied) and the solve can trade that axis against a
  tilt of the base. The fix is more varied poses, not more of the same.
- **rotation axes spread** -- warns when the sweep only rotated about one axis.
- **mount rotation scatter** -- per-pause deviation of each mount rotation from its mean.
- **leave-one-park-out** -- with several parks, how well mounts solved without one park predict
  that park's tracker positions.
- **chassis pair distance** -- measured over the run versus the solved mounts.

`--bag` solves from a recording of the same tf topics, `--tool-frame` picks a different link for
the gripper tracker, and `--self-test` runs the whole pipeline on a synthetic sweep with known
mounts. If the robot's tree is namespaced, list its topics: `--tf-topics /tf /my_robot/tf
--tf-static-topics /tf_static /my_robot/tf_static`; if its frames carry a prefix, name them:
`--base-frame my_robot/base_link --tool-frame my_robot/arm_end_link`.

`--session <folder>` solves from a `record_session` folder (`record_session --profile mounts`
records this sweep): the robot's tree comes from its `bag/`, and the tracker poses are replayed
from the raw `session.rec` against a calibration of your choice (`--calibration`, default the
installed one) with the filter flags the session was recorded with. The mounts can therefore be
re-solved after every recalibration without touching the robot. `--poses` reuses an earlier
replay. Any moment with the base parked and the arm held still counts as a pause, including the
stops of a `--profile calib` session.

# Tracker frames on the robot

`libsurvive_ros2.launch.py` gives a tf tree rooted at `libsurvive_world` with one child per
tracker, named by serial (e.g. `LHR-804A1B3A`). `libsurvive_ros2_frames.launch.py` adds the
frames the trackers are bolted to, from a small YAML config:

```sh
$ ros2 launch libsurvive_ros2 libsurvive_ros2_frames.launch.py \
    namespace:=libsurvive frames_config:=/path/to/robot_frames.yaml
```

It includes the driver with `tf_remap:=true`, so with `namespace:=libsurvive` the whole tree is on
`/libsurvive/tf` and `/libsurvive/tf_static`, and adds a static transform from each tracker to
its frame (and optionally a parent for `libsurvive_world`). The driver's other launch arguments
are forwarded unchanged.

**This is a separate measurement tree, not part of the robot's TF tree.** Use it to compare the
trackers with odometry, SLAM or forward kinematics (e.g. with `measure_accuracy` or
`calibrate_tracker_mounts`). Do not merge it into the robot's `/tf`: standard tf listeners read
one topic pair, and a frame the robot already publishes (e.g. `base_link` below `odom`) would get
a second parent. Give the frames here their own names, such as `lighthouse/base_link`, and give
each tracker its own frame even when two sit on the same link (`lighthouse/LHR-AAAA/base_link`,
`lighthouse/LHR-BBBB/base_link`): each tracker gives its own estimate of that link. Using the
trackers for localization needs a fusion node that publishes into the robot's tree.

## The `frames_config` YAML

See [`config/robot_frames.yaml`](config/robot_frames.yaml) for the commented template (copy it
rather than editing the one in the package share directory). The shape:

```yaml
tracking_frame: libsurvive_world   # sanity check only; must match the driver's setting

trackers:
  - serial: LHR-804A1B3A           # find yours: /cfg topic, /tf, or `measure_accuracy --duration 10`
    frame: lighthouse/base_link    # the frame this tracker is bolted to
    xyz: [0.0, 0.0, -0.05]         # tracker -> frame
    rpy: [0.0, 0.0, 0.0]
```

The number of trackers is only known at runtime and the XML and YAML launch formats cannot loop
over a loaded list, so the data stays in a plain YAML file and the launch file is Python.

**Direction matters.** libsurvive already publishes `<world frame> -> <tracker serial>`, and TF
allows one parent per frame, so every entry is `<tracker serial> (parent) -> <your frame>
(child)`. If you have the offset the other way round (e.g. from CAD or a URDF), set
`invert: true` on that entry and give the transform as you have it.

# Example visualization with Foxglove

After launch the stack (with `rosbridge:=true`), navigate to [this Foxglove link](https://studio.foxglove.dev/?ds=rosbridge-websocket&ds.url=ws%3A%2F%2Flocalhost%3A9090
) and you should see the data streaming:

![alt text](doc/foxglove.png)

Now move the tracker around and you should see its corresponding transform move around inn the user interface.

# Common questions

- **I don't see any data streaming** Examine the console log. If you see a LIBUSB error, chances are high that you either haven't installed the udev rules, or you haven't mounted the /dev/bus/usb volume correctly into the docker container.

- **How do I configure this for my specific tracker ID?** There's no need -- the libsurvive driver will enumerate all devices, query their ID and publish this ID as the transform name using the TF2 standard topic `/tf`. Base station positions change less frequently, and so they are published at a lowe rate on `/tf_static`.

- **The base stations locations are not where I'd expect them to be** -- The calibration phase of libsurvive works out the relative location of the base stations. It has no idea of their orientation with respect to the room. To fix this, you will need to write your own static transform broadcaster to provide the relationship between your world frame and the `libsurvive_world` frame.

- **My trackers are rigidly mounted but the pose jumps** -- This is almost always a base station pose being re-solved underneath you, which moves the whole `libsurvive_world` frame. Record `/tf_static` alongside `/tf` and check whether the jumps line up with the base station transforms changing, and look for `Attempting to solve for` or `Position found for LH` in the driver log. See [Base station calibration](#base-station-calibration) for the two ways this happens and how the package prevents both.

- **My chassis trackers drift when the robot accelerates or brakes** -- Almost always one of them is down to a single visible base station at that moment. Two base stations that are calibrated but switched off, asleep, or blocked by the robot itself look exactly like this. Confirm every base station is transmitting; [Filter tuning](#filter-tuning) explains why no filter setting fixes this.

- **I need to send extra arguments to the driver** -- Use the `driver_extra_args` launch argument; it is appended to the driver command line whenever the driver runs against a locked calibration. For the bundled filter tuning, use `filter_profile` -- see [Filter tuning](#filter-tuning).
