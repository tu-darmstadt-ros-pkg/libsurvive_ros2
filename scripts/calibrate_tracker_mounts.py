#!/usr/bin/env python3
# Copyright 2026 Aljoscha Schmidt
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

r"""
Calibrate where each tracker sits on the robot, from one sweep of the arm.

Setup this is written for: two trackers bolted to the chassis, one bolted to the gripper.
Wanted: the fixed transform from each tracker to the robot link it is mounted on.

Measuring those with a ruler does not work well. libsurvive reports the pose of the tracker's
internal origin, which cannot be located on the housing to better than a centimetre or so.
Driving the base does not work well either: a skid-steer base only ever rotates about one axis,
which leaves the height, roll and pitch of a chassis tracker unobservable. Moving the arm
rotates about several axes, so one arm sweep calibrates all three mounts at once.

Park the base, keep all three trackers in view of the base stations, and move the arm through
20-40 poses that rotate the gripper about at least two different axes, pausing ~3 s at each.
Every pause yields one observation:

    A_i = pose of the gripper tracker relative to a chassis tracker   (from libsurvive)
    B_i = pose of the tool link relative to the base link             (forward kinematics)

The unknowns X (tool link in the gripper tracker's frame) and Y (base link in the chassis
tracker's frame) satisfy A_i X = Y B_i for every pause -- the robot-world/hand-eye problem.
Its closed form (Shah 2013) is only used as a starting point here, because a lighthouse
tracker's *orientation* is not good enough for it: the orientation comes from an 8 cm sensor
constellation and absorbs whatever inconsistency is left between the base stations. Measured
on one robot (doc/tuning_notes.md), two rigidly mounted chassis trackers disagree in
orientation by 1 to 4 degrees from one parking spot to the next while their positions agree to
2 mm, and expressing the gripper tracker in a chassis tracker's frame multiplies that by the
arm's reach. So the
translations are solved from tracker *positions* only: one unknown base pose per "park" (a
stretch during which the base did not move) plus the position of every tracker origin on its
link, fitted to the world positions of all trackers at every pause. The mount rotations are
then robust means of per-pause estimates, where a tracker's orientation error enters once,
unamplified. The report includes the standard deviation of every solved position, which is
how a sweep with too little variety shows itself: hold the gripper in clearly different
orientations (rotate the wrist, point it up, forward and sideways) and reaches, not just
different heights.

Timing: tracker poses are keyed by *receive* time rather than by header stamp, and only ever
averaged over windows in which nothing moves, so the result does not depend on latency
between the libsurvive and robot pipelines.

Usage:
    ros2 run libsurvive_ros2 calibrate_tracker_mounts \
        --gripper-tracker LHR-CCCC --base-trackers LHR-AAAA LHR-BBBB
    ros2 run libsurvive_ros2 calibrate_tracker_mounts --bag mounts_run
    ros2 run libsurvive_ros2 calibrate_tracker_mounts --session ~/bags/libsurvive_<date>
    ros2 run libsurvive_ros2 calibrate_tracker_mounts --self-test

`--session` takes a folder written by record_session.py: the robot's tree is read from its
bag/, but the tracker poses are replayed from its raw session.rec against a lighthouse
calibration of your choice (default: the installed one), so a recording made before the base
stations were recalibrated is still usable, and the bag's own tracker transforms -- from
whatever calibration was live at the time -- are ignored.
"""

import argparse
import bisect
from collections import defaultdict
import datetime
from itertools import combinations
import math
import os
import re
import select
import shutil
import subprocess
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp
import yaml

AUTHORITY = 'calibrate_tracker_mounts'
DEFAULT_OUTPUT = os.path.join(
    os.path.expanduser('~'), '.config', 'libsurvive', 'tracker_mounts.yaml')
DEFAULT_CALIBRATION = os.path.join(
    os.path.expanduser('~'), '.config', 'libsurvive', 'lighthouse_calibration.json')

# The --session replay runs against a locked calibration, with the filter flags the session was
# recorded with (its manifest's driver_args), so the poses match what the live driver produced.
REPLAY_FLAGS = '--disable-calibrate 1'

# A rotation residual of 1 mrad is scored like a translation residual of this many metres times
# 1e-3. One metre is about the arm's reach, so both then measure "how far off is the gripper".
ROT_WEIGHT_M_PER_RAD = 1.0

# Speed is judged over this baseline rather than between neighbouring samples: at 20 Hz a
# millimetre of tracker jitter would otherwise register as 2 cm/s of motion.
STILL_BASELINE_S = 0.5

# A pause only ends after this much continuous motion. One jittery sample must not split a
# pause in two: tracker noise trips the speed threshold now and then, real motion trips it
# for many samples in a row.
STILL_GAP_S = 0.2

# A pause whose samples spread more than this about their mean was not a pause (the arm crept,
# or a tracker glitched) and is discarded rather than averaged.
MAX_FK_SPREAD_M, MAX_FK_SPREAD_RAD = 0.003, 0.003
MAX_TRACKER_SPREAD_M, MAX_TRACKER_SPREAD_RAD = 0.010, 0.010


# ---------------------------------------------------------------------------
# SE(3) helpers on 4x4 numpy matrices
# ---------------------------------------------------------------------------

def make_pose(rotation, translation):
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = translation
    return pose


def pose_from_msg(transform):
    """geometry_msgs/Transform -> 4x4 matrix."""
    t, r = transform.translation, transform.rotation
    rotation = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
    return make_pose(rotation, [t.x, t.y, t.z])


def invert(pose):
    rotation_t = pose[:3, :3].T
    return make_pose(rotation_t, -rotation_t @ pose[:3, 3])


def rotvec(rotation):
    return Rotation.from_matrix(rotation).as_rotvec()


def rotation_angle(rotation):
    """Angle of a rotation matrix without going through scipy (hot path)."""
    return math.acos(max(-1.0, min(1.0, (np.trace(rotation) - 1.0) / 2.0)))


def pose_difference(a, b):
    """(metres, radians) separating two poses expressed in the same frame."""
    return (float(np.linalg.norm(a[:3, 3] - b[:3, 3])),
            rotation_angle(a[:3, :3].T @ b[:3, :3]))


def mean_pose(poses):
    rotation = Rotation.from_matrix(np.array([p[:3, :3] for p in poses])).mean().as_matrix()
    return make_pose(rotation, np.mean([p[:3, 3] for p in poses], axis=0))


def project_so3(matrix):
    u, _, vt = np.linalg.svd(matrix)
    return u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt


def rpy_from_rotation(rotation):
    """roll, pitch, yaw with tf2's setRPY convention (extrinsic x-y-z)."""
    return [float(v) for v in Rotation.from_matrix(rotation).as_euler('xyz')]


def quat_xyzw(rotation):
    return [float(v) for v in Rotation.from_matrix(rotation).as_quat()]


def format_pose(pose):
    xyz, rpy = pose[:3, 3], rpy_from_rotation(pose[:3, :3])
    return 'xyz [m] %+.4f %+.4f %+.4f   rpy [rad] %+.4f %+.4f %+.4f' % (*xyz, *rpy)


# ---------------------------------------------------------------------------
# Collection
# ---------------------------------------------------------------------------

class Observation:
    """One pause of the arm: averaged tracker poses (world frame) and the averaged FK pose."""

    def __init__(self, time, trackers, fk, count):
        self.time, self.trackers, self.fk, self.count = time, trackers, fk, count
        self.park = 0


class Samples:
    """Time-aligned snapshots plus a per-sample "nothing moved over the last 0.5 s" flag."""

    def __init__(self, still_speed, still_rate):
        self.times, self.trackers, self.fk, self.still = [], [], [], []
        self.still_speed, self.still_rate = still_speed, still_rate
        self.serials = ()

    def add(self, time, trackers, fk, serials):
        self.times.append(time)
        self.trackers.append(trackers)
        self.fk.append(fk)
        if tuple(serials) != self.serials:
            # The set of trackers that must hold still changed (auto role assignment picked up
            # a new serial): flags computed against the old set are void.
            self.serials = tuple(serials)
            self.still = []
        while len(self.still) < len(self.times):
            self.still.append(self._is_still(len(self.still)))

    def _valid(self, i):
        return self.fk[i] is not None and all(
            self.trackers[i].get(s) is not None for s in self.serials)

    def _is_still(self, i):
        j = bisect.bisect_right(self.times, self.times[i] - STILL_BASELINE_S) - 1
        if j < 0 or not self.serials or not (self._valid(i) and self._valid(j)):
            return False
        elapsed = self.times[i] - self.times[j]
        if elapsed <= 0:
            return False
        pairs = [(self.fk[j], self.fk[i])]
        pairs += [(self.trackers[j][s], self.trackers[i][s]) for s in self.serials]
        for a, b in pairs:
            dist, angle = pose_difference(a, b)
            if dist / elapsed > self.still_speed or angle / elapsed > self.still_rate:
                return False
        return True


class TransformSink:
    """
    Routes incoming transforms to where the calibration needs them.

    Tracker poses (children of the world frame) go into per-serial series keyed by receive
    time. Everything else is the robot's own tree and goes into a tf2 buffer, which composes
    the base-to-tool chain and interpolates it in time.
    """

    def __init__(self, world_frame, cache_seconds):
        from rclpy.duration import Duration
        from tf2_ros import Buffer
        self.world_frame = world_frame
        self.buffer = Buffer(cache_time=Duration(seconds=cache_seconds))
        self.times = defaultdict(list)
        self.poses = defaultdict(list)
        # False once tracker poses come from a replay instead of the incoming transforms.
        self.use_world = True

    def add(self, msg, receive_time, is_static):
        for tf in msg.transforms:
            if tf.header.frame_id == self.world_frame:
                # Base stations are children of the world frame too, but on tf_static.
                if not is_static and self.use_world:
                    self.times[tf.child_frame_id].append(receive_time)
                    self.poses[tf.child_frame_id].append(pose_from_msg(tf.transform))
            elif is_static:
                self.buffer.set_transform_static(tf, AUTHORITY)
            else:
                self.buffer.set_transform(tf, AUTHORITY)

    def tracker_at(self, serial, time, max_age):
        times = self.times.get(serial)
        if not times:
            return None
        i = bisect.bisect_right(times, time) - 1
        if i < 0 or time - times[i] > max_age:
            return None
        return self.poses[serial][i]

    def fk_at(self, base_frame, tool_frame, ros_time):
        from tf2_ros import TransformException
        try:
            tf = self.buffer.lookup_transform(base_frame, tool_frame, ros_time)
        except TransformException:
            return None
        return pose_from_msg(tf.transform)

    def sample(self, samples, time, ros_time, serials, args):
        serials = serials or sorted(self.times)
        trackers = {s: self.tracker_at(s, time, args.max_age) for s in self.times}
        samples.add(time, trackers, self.fk_at(args.base_frame, args.tool_frame, ros_time),
                    serials)


def required_serials(args):
    if args.gripper_tracker and args.base_trackers:
        return [args.gripper_tracker] + list(args.base_trackers)
    return None  # auto: every serial seen so far has to hold still


def enter_pressed():
    if not sys.stdin.isatty():
        return False
    try:
        ready, _, _ = select.select([sys.stdin], [], [], 0)
    except (OSError, ValueError):
        return False
    if ready:
        sys.stdin.readline()
        return True
    return False


def collect_live(args, sink):
    import rclpy
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node('libsurvive_calibrate_tracker_mounts')
    clock = node.get_clock()

    def now():
        return clock.now().nanoseconds * 1e-9

    def handler(is_static):
        def callback(msg):
            sink.add(msg, now(), is_static)
        return callback

    latched = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic in args.tf_topics:
        node.create_subscription(TFMessage, topic, handler(False), 100)
    for topic in args.tf_static_topics:
        node.create_subscription(TFMessage, topic, handler(True), latched)

    samples = Samples(args.still_speed, args.still_rate)
    serials = required_serials(args)
    period = 1.0 / args.rate
    start = now()
    next_sample, next_status = start, start + 2.0
    end = start + args.duration if args.duration > 0 else None

    print('Park the base. Move the arm to a pose, hold it ~3 s, move on; rotate the gripper '
          'about at least two different axes over the run.')
    print('Press ENTER to solve%s, Ctrl-C to abort.\n' % (
        ' (or wait %.0f s)' % args.duration if end else ''))
    last_windows = -1
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            t = now()
            if t >= next_sample:
                sink.sample(samples, t, Time(), serials, args)
                next_sample += period
            if t >= next_status:
                next_status += 2.0
                windows = len(find_windows(samples, args))
                fk = 'ok' if samples.fk and samples.fk[-1] is not None else 'MISSING'
                seen = ', '.join(sorted(sink.times)) or 'none yet'
                state = 'still' if samples.still and samples.still[-1] else 'moving'
                if windows != last_windows or int(t - start) % 10 == 0:
                    print('  %4.0f s   pauses captured %2d   arm %-6s   fk %-7s   trackers %s'
                          % (t - start, windows, state, fk, seen))
                    last_windows = windows
            if end and t >= end:
                break
            if enter_pressed():
                break
    except KeyboardInterrupt:
        print('  interrupted, solving with what was captured')
    node.destroy_node()
    rclpy.shutdown()
    return samples


def collect_bag(args, sink):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    wanted = set(args.tf_topics) | set(args.tf_static_topics)
    available = {t.name for t in reader.get_all_topics_and_types()}
    missing = wanted - available
    if missing:
        print('  note: topic(s) not in bag: %s' % ', '.join(sorted(missing)))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(wanted & available)))

    static_topics = set(args.tf_static_topics)
    first = last = None
    while reader.has_next():
        topic, data, receive_ns = reader.read_next()
        t = receive_ns * 1e-9
        sink.add(deserialize_message(data, TFMessage), t, topic in static_topics)
        first = t if first is None else first
        last = t
    if first is None:
        raise SystemExit('bag contains no tf messages on the requested topics')

    samples = Samples(args.still_speed, args.still_rate)
    serials = required_serials(args)
    for t in np.arange(first, last, 1.0 / args.rate):
        sink.sample(samples, float(t), Time(nanoseconds=int(t * 1e9)), serials, args)
    print('  bag: %.0f s, %d samples, trackers seen: %s'
          % (last - first, len(samples.times), ', '.join(sorted(sink.times)) or 'none'))
    return samples


def recording_t0(session):
    """Epoch seconds of the raw recording's time 0, from the driver's first log line."""
    log = os.path.join(session, 'driver.log')
    for line in open(log, errors='replace'):
        match = re.search(r'\[(\d+\.\d+)\].*Start listening for events', line)
        if match:
            return float(match.group(1)) - 0.005  # same offset calibrate_from_recording uses
    raise SystemExit('%s has no "Start listening for events" line; cannot align the replay '
                     'with the bag' % log)


def find_replay(explicit):
    if explicit:
        return explicit
    beside = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'libsurvive_replay')
    if os.access(beside, os.X_OK):
        return beside
    try:
        prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'libsurvive_ros2'], capture_output=True,
                                text=True, check=True).stdout.strip()
        installed = os.path.join(prefix, 'lib', 'libsurvive_ros2', 'libsurvive_replay')
        if os.access(installed, os.X_OK):
            return installed
    except (OSError, subprocess.CalledProcessError):
        pass
    return shutil.which('libsurvive_replay')


# libsurvive options that select files, inputs or the calibration mode. A replay sets these
# itself; taken from a session manifest they could, e.g., point -c at the installed calibration,
# which libsurvive then overwrites on exit. Keep in sync between the replay scripts.
UNSAFE_REPLAY_OPTIONS = {
    'configfile', 'init-configfile', 'record', 'record-stdout', 'usbmon-record', 'playback',
    'playback-factor', 'playback-start-time', 'playback-time', 'disable-calibrate',
    'force-calibrate', 'h', 'm',
}
SHORT_OPTIONS = {'c': 'configfile', 'p': 'poser', 'l': 'lighthousecount', 'v': 'v'}


def replay_safe_flags(flags):
    """
    Split libsurvive flags into (kept, dropped), parsing them the way libsurvive does.

    An option is `--name` or a short form such as `-c`; it takes the next token as its value
    unless that is the last token or another option (a token starting with '-' that is not a
    number).
    """
    tokens = flags.split()
    kept, dropped, i = [], [], 0
    while i < len(tokens):
        token = tokens[i]
        if not token.startswith('-') or len(token) < 2:
            dropped.append(token)
            i += 1
            continue
        name = token[2:] if token.startswith('--') else SHORT_OPTIONS.get(token[1], token[1])
        nxt = tokens[i + 1] if i + 1 < len(tokens) else None
        has_value = nxt is not None and not (nxt.startswith('-') and not _is_number(nxt))
        group = tokens[i:i + 2] if has_value else [token]
        bare = name[3:] if name.startswith('no-') else name
        (dropped if bare in UNSAFE_REPLAY_OPTIONS else kept).extend(group)
        i += len(group)
    return ' '.join(kept), ' '.join(dropped)


def _is_number(token):
    try:
        float(token)
        return True
    except ValueError:
        return False


def collect_session(args, sink):
    """Robot tree from the session's bag, tracker poses from a replay of its raw recording."""
    session = args.session
    t0 = recording_t0(session)
    poses = args.poses
    if not poses:
        replay = find_replay(args.replay)
        if not replay:
            raise SystemExit('libsurvive_replay not found; build the package or pass --replay')
        work = os.path.join(session, 'calibration')
        os.makedirs(work, exist_ok=True)
        poses = os.path.join(work, 'poses_mounts.txt')
        # libsurvive_replay writes its config back when it exits: replay against a copy so the
        # installed calibration is never touched.
        lock = os.path.join(work, 'lock_mounts.json')
        shutil.copyfile(args.calibration, lock)
        flags = REPLAY_FLAGS
        manifest_path = os.path.join(session, 'manifest.yaml')
        if os.path.isfile(manifest_path):
            with open(manifest_path) as handle:
                kept, dropped = replay_safe_flags(
                    (yaml.safe_load(handle) or {}).get('driver_args') or '')
            if dropped:
                print('  ignoring manifest driver_args that a replay must not take: %s' % dropped)
            flags += ' ' + kept
        print('  replaying session.rec against %s with %s ...' % (args.calibration, flags))
        with open(poses, 'w') as out, open(poses + '.log', 'w') as log:
            subprocess.run([replay, '--playback', os.path.join(session, 'session.rec'),
                            '--playback-factor', '0', '-c', os.path.abspath(lock)]
                           + flags.split(), stdout=out, stderr=log, check=True)
    count = 0
    with open(poses) as handle:
        for line in handle:
            parts = line.split()
            if len(parts) != 10 or not parts[0].startswith('LHR-'):
                continue
            xyz = [float(v) for v in parts[3:6]]
            qw, qx, qy, qz = (float(v) for v in parts[6:10])
            sink.times[parts[0]].append(t0 + float(parts[2]))
            sink.poses[parts[0]].append(
                make_pose(Rotation.from_quat([qx, qy, qz, qw]).as_matrix(), xyz))
            count += 1
    if not count:
        raise SystemExit('%s holds no tracker poses' % poses)
    print('  replay: %d tracker poses from %s' % (count, poses))
    sink.use_world = False
    args.bag = os.path.join(session, 'bag')
    return collect_bag(args, sink)


# ---------------------------------------------------------------------------
# Pauses -> observations
# ---------------------------------------------------------------------------

def find_windows(samples, args, unsteady=None):
    """
    Cut the sample stream into pauses and average each into one Observation.

    `unsteady`, if given, is a list that receives the pauses discarded for not holding still.
    """
    times = np.asarray(samples.times)
    n = len(times)
    windows, start, last_still = [], None, None
    for i in range(n):
        if samples.still[i]:
            if start is None:
                start = i
            last_still = i
        elif start is not None and times[i] - times[last_still] > STILL_GAP_S:
            windows.append((start, last_still))
            start = None
    if start is not None:
        windows.append((start, last_still))

    observations = []
    for a, b in windows:
        if times[b] - times[a] < args.min_still:
            continue
        lo, hi = times[a] + args.settle, times[b] - args.settle
        # A window may bridge a gap of up to STILL_GAP_S whose samples were flagged as moving,
        # or had no tracker pose at all; only the still samples are averaged.
        selected = [i for i in range(a, b + 1) if lo <= times[i] <= hi and samples.still[i]]
        if len(selected) < 3:
            continue
        fk = mean_pose([samples.fk[i] for i in selected])
        trackers = {s: mean_pose([samples.trackers[i][s] for i in selected])
                    for s in samples.serials}
        spreads = [(pose_difference(fk, samples.fk[i]), MAX_FK_SPREAD_M, MAX_FK_SPREAD_RAD)
                   for i in selected]
        spreads += [(pose_difference(trackers[s], samples.trackers[i][s]),
                     MAX_TRACKER_SPREAD_M, MAX_TRACKER_SPREAD_RAD)
                    for s in samples.serials for i in selected]
        if any(d > max_d or r > max_r for (d, r), max_d, max_r in spreads):
            if unsteady is not None:
                unsteady.append((times[a], times[b]))
            continue
        observations.append(Observation(float(np.mean(times[selected])), trackers, fk,
                                        len(selected)))
    return observations


def drop_repeats(observations):
    """
    Drop pauses at an arm pose already captured while the base was parked at the same spot.

    The same arm pose at a *different* park is kept: it helps pin down that park's base pose.
    """
    kept = []
    for obs in observations:
        if all(max(pose_difference(obs.fk, k.fk)[0] > 0.002,
                   pose_difference(obs.fk, k.fk)[1] > 0.002)
               for k in kept if k.park == obs.park):
            kept.append(obs)
    return kept, len(observations) - len(kept)


def group_parks(observations, bases, max_move=0.02):
    """
    Tag every observation with the index of the park (unmoved base) it belongs to.

    A new park starts whenever a chassis tracker's world position has moved by more than
    `max_move` since the previous pause. The threshold is well above the few mm a tracked
    chassis settles by as the arm's weight moves around (that is fitted as residual, not as a
    new park) and well below the distance between two deliberate parking spots.
    """
    park, previous = -1, None
    for obs in observations:
        here = [obs.trackers[ref][:3, 3] for ref in bases]
        if previous is None or any(np.linalg.norm(a - b) > max_move
                                   for a, b in zip(here, previous)):
            park += 1
        obs.park = park
        previous = here
    return park + 1


def assign_roles(observations, args):
    """Return (gripper serial, [chassis serials]), from the flags or from the data."""
    if args.gripper_tracker and args.base_trackers:
        return args.gripper_tracker, list(args.base_trackers)
    serials = sorted(observations[0].trackers)
    if len(serials) != 3:
        raise SystemExit(
            'saw %d tracker(s) (%s); give --gripper-tracker and --base-trackers explicitly '
            'unless exactly three are in view' % (len(serials), ', '.join(serials) or 'none'))
    if args.gripper_tracker:
        return args.gripper_tracker, [s for s in serials if s != args.gripper_tracker]
    if args.base_trackers:
        return next(s for s in serials if s not in args.base_trackers), list(args.base_trackers)

    # The chassis pair is the one whose separation never changes across the arm sweep.
    def spread(pair):
        d = [np.linalg.norm(o.trackers[pair[0]][:3, 3] - o.trackers[pair[1]][:3, 3])
             for o in observations]
        return max(d) - min(d)
    bases = min(combinations(serials, 2), key=spread)
    gripper = next(s for s in serials if s not in bases)
    print('  roles from the data: gripper %s, chassis %s (pair separation varies by %.1f mm; '
          'override with --gripper-tracker / --base-trackers if wrong)'
          % (gripper, ' and '.join(bases), spread(bases) * 1e3))
    return gripper, list(bases)


# ---------------------------------------------------------------------------
# Solve: positions first, rotations as robust means (see the module docstring for why)
# ---------------------------------------------------------------------------

def build_problem(observations, gripper, bases):
    """Build A per chassis reference (gripper tracker in that tracker's frame) and B (FK)."""
    b_list = [o.fk for o in observations]
    a_by_ref = {ref: [invert(o.trackers[ref]) @ o.trackers[gripper] for o in observations]
                for ref in bases}
    return a_by_ref, b_list


def solve_closed_form(a_list, b_list):
    """
    Shah (2013): rotations from one SVD via the Kronecker product, then linear translations.

    R_A R_X R_B^T = R_Y  <=>  (R_B kron R_A) vec(R_X) = vec(R_Y)  (column-major vec), and the
    Kronecker factor is orthogonal, so the best pair maximises vec(R_Y)^T T vec(R_X) with
    T = sum_i (R_Bi kron R_Ai): the leading singular vectors of T. Used as the starting point.
    """
    t_mat = sum(np.kron(b[:3, :3], a[:3, :3]) for a, b in zip(a_list, b_list))
    u, _, vt = np.linalg.svd(t_mat)
    r_x = vt[0].reshape(3, 3, order='F')
    r_y = u[:, 0].reshape(3, 3, order='F')
    if np.linalg.det(r_x) < 0:
        r_x, r_y = -r_x, -r_y
    r_x, r_y = project_so3(r_x), project_so3(r_y)

    # t_A + R_A t_X = R_Y t_B + t_Y  ->  [R_A  -I] [t_X; t_Y] = R_Y t_B - t_A
    lhs = np.vstack([np.hstack([a[:3, :3], -np.eye(3)]) for a in a_list])
    rhs = np.concatenate([r_y @ b[:3, 3] - a[:3, 3] for a, b in zip(a_list, b_list)])
    solution = np.linalg.lstsq(lhs, rhs, rcond=None)[0]
    return make_pose(r_x, solution[:3]), make_pose(r_y, solution[3:])


class PositionProblem:
    """
    Tracker world positions as a function of the mount positions and one pose per park.

    Parameters: [a_ref (3) for every chassis tracker] [g (3)] [rotvec (3), t (3) per park], where
    a_ref is the chassis tracker origin in the base link and g the gripper tracker origin in the
    tool link. Residuals: measured minus predicted world position of every tracker at every pause.
    """

    def __init__(self, observations, gripper, bases, n_parks):
        self.observations, self.gripper = observations, gripper
        self.bases, self.n_parks = bases, n_parks
        self.n_mounts = 3 * (len(bases) + 1)

    def unpack(self, params):
        mounts = {ref: params[3 * k:3 * k + 3] for k, ref in enumerate(self.bases)}
        mounts[self.gripper] = params[3 * len(self.bases):self.n_mounts]
        parks = []
        for p in range(self.n_parks):
            k = self.n_mounts + 6 * p
            parks.append(make_pose(Rotation.from_rotvec(params[k:k + 3]).as_matrix(),
                                   params[k + 3:k + 6]))
        return mounts, parks

    def predicted(self, mounts, park, obs):
        """World position of every tracker for one pause, given the park's base pose."""
        out = {ref: park[:3, :3] @ mounts[ref] + park[:3, 3] for ref in self.bases}
        tool_t_g = obs.fk[:3, :3] @ mounts[self.gripper] + obs.fk[:3, 3]
        out[self.gripper] = park[:3, :3] @ tool_t_g + park[:3, 3]
        return out

    def residuals(self, params, subset=None):
        mounts, parks = self.unpack(params)
        out = []
        for obs in subset if subset is not None else self.observations:
            predicted = self.predicted(mounts, parks[obs.park], obs)
            for serial in self.bases + [self.gripper]:
                out.append(obs.trackers[serial][:3, 3] - predicted[serial])
        return np.concatenate(out)

    def initial(self, x, ys):
        """Return a closed-form hand-eye starting point (X, Y per chassis tracker)."""
        ref = self.bases[0]
        params = np.zeros(self.n_mounts + 6 * self.n_parks)
        for k, r in enumerate(self.bases):
            params[3 * k:3 * k + 3] = invert(ys[r])[:3, 3]
        params[3 * len(self.bases):self.n_mounts] = invert(x)[:3, 3]
        for p in range(self.n_parks):
            obs = next(o for o in self.observations if o.park == p)
            world_t_base = obs.trackers[ref] @ ys[ref]
            k = self.n_mounts + 6 * p
            params[k:k + 3] = rotvec(world_t_base[:3, :3])
            params[k + 3:k + 6] = world_t_base[:3, 3]
        return params

    def fit(self, params0, subset=None):
        return least_squares(self.residuals, params0, loss='soft_l1', f_scale=0.005,
                             kwargs={'subset': subset})

    def sigmas(self, result):
        """Return each parameter's standard deviation from the fit's Jacobian."""
        jac = result.jac
        dof = max(1, jac.shape[0] - jac.shape[1])
        variance = 2.0 * result.cost / dof
        try:
            cov = np.linalg.inv(jac.T @ jac) * variance
        except np.linalg.LinAlgError:
            return np.full(jac.shape[1], np.inf)
        return np.sqrt(np.maximum(np.diag(cov), 0.0))


def robust_mean_rotation(rotations, keep_fraction=0.7):
    """Mean rotation after discarding the pauses that deviate most; returns (mean, deviations)."""
    stack = Rotation.from_matrix(np.array(rotations))
    mean = stack.mean()
    deviation = (mean.inv() * stack).magnitude()
    cutoff = np.percentile(deviation, 100 * keep_fraction) + 0.005
    kept = [r for r, d in zip(rotations, deviation) if d <= cutoff]
    mean = Rotation.from_matrix(np.array(kept)).mean()
    deviation = (mean.inv() * stack).magnitude()
    return mean.as_matrix(), deviation


def mount_rotations(observations, gripper, bases, parks):
    """
    Per-pause rotation estimates for every mount, averaged robustly.

    Returns rotation of the base link in each chassis tracker's frame, of the tool link in the
    gripper tracker's frame, and the per-pause deviations [rad] for each.
    """
    estimates = {serial: [] for serial in bases + [gripper]}
    for obs in observations:
        world_r_base = parks[obs.park][:3, :3]
        for ref in bases:
            estimates[ref].append(obs.trackers[ref][:3, :3].T @ world_r_base)
        world_r_tool = world_r_base @ obs.fk[:3, :3]
        estimates[gripper].append(obs.trackers[gripper][:3, :3].T @ world_r_tool)
    means, deviations = {}, {}
    for serial, rotations in estimates.items():
        means[serial], deviations[serial] = robust_mean_rotation(rotations)
    return means, deviations


def rotation_diversity(b_list):
    """
    Singular values (normalised) of the arm's relative rotation axes.

    All rotations about one axis leave the gripper mount's position along that axis
    unobservable. The second value says how much of a second axis the sweep contained.
    """
    axes = [rotvec(invert(b_list[i])[:3, :3] @ b_list[j][:3, :3])
            for i, j in combinations(range(len(b_list)), 2)]
    s = np.linalg.svd(np.array(axes), compute_uv=False)
    return s / s[0] if s[0] > 0 else s


def solve(observations, gripper, bases, args):
    n_parks = max(o.park for o in observations) + 1
    a_by_ref, b_list = build_problem(observations, gripper, bases)

    # Starting point: closed-form hand-eye per chassis reference.
    single = {ref: solve_closed_form(a_by_ref[ref], b_list) for ref in bases}
    x0 = single[bases[0]][0]
    y0 = {ref: single[ref][1] for ref in bases}

    problem = PositionProblem(observations, gripper, bases, n_parks)
    result = problem.fit(problem.initial(x0, y0))
    mounts, parks = problem.unpack(result.x)
    sigmas = problem.sigmas(result)
    rotations, deviations = mount_rotations(observations, gripper, bases, parks)

    print('\nSolve quality')
    diversity = rotation_diversity(b_list)
    ok = diversity[1] >= 0.25 if len(diversity) > 1 else False
    print('  arm rotation axes spread: %s   %s' % (
        ' / '.join('%.2f' % v for v in diversity),
        'ok' if ok else 'WEAK -- rotate about a second axis, the gripper mount is ill-determined'))
    print('  %d pauses at %d park(s) of the base' % (len(observations), n_parks))

    residuals = problem.residuals(result.x).reshape(-1, len(bases) + 1, 3)
    norms = np.linalg.norm(residuals, axis=2) * 1e3
    print('  position residuals (measured vs predicted world position, per tracker):')
    for k, serial in enumerate(bases + [gripper]):
        rms = np.sqrt(np.mean(norms[:, k] ** 2))
        print('    %-14s rms %5.1f mm   max %5.1f mm' % (serial, rms, norms[:, k].max()))
    worst = sorted(((norms[i, k], i, serial) for i in range(len(observations))
                    for k, serial in enumerate(bases + [gripper])), reverse=True)
    print('  worst pauses: %s'
          % ', '.join('#%d %s (%.1f mm)' % (i, s, mm) for mm, i, s in worst[:3]))

    print('  solved mount positions with standard deviations [mm] -- large values mean the sweep'
          ' did not constrain that axis:')
    weak = False
    for k, serial in enumerate(bases + [gripper]):
        frame = args.tool_frame if serial == gripper else args.base_frame
        sd = sigmas[3 * k:3 * k + 3] * 1e3
        weak |= sd.max() > 10.0
        print('    %-14s in %-16s xyz %+.4f %+.4f %+.4f   +/- %5.1f %5.1f %5.1f'
              % (serial, frame, *mounts[serial], *sd))
    if weak:
        print('    WEAK -- some position is uncertain by more than 10 mm; add arm poses with other'
              ' orientations of the gripper')

    print('  mount rotations, per-pause deviation from the mean [deg] (median / p90 / max):')
    for serial in bases + [gripper]:
        d = np.degrees(deviations[serial])
        print('    %-14s %5.2f / %5.2f / %5.2f'
              % (serial, np.median(d), np.percentile(d, 90), d.max()))

    if n_parks >= 2:
        # Predict each park's pauses from a solve without that park (its own base pose is
        # re-fitted with the mounts held fixed): how well the mounts carry over.
        errors = []
        for p in range(n_parks):
            train = [o for o in observations if o.park != p]
            test = [o for o in observations if o.park == p]
            held = problem.fit(result.x, subset=train).x.copy()
            k = problem.n_mounts + 6 * p

            def park_only(pose, held=held, k=k, test=test):
                held[k:k + 6] = pose
                return problem.residuals(held, subset=test)
            refit = least_squares(park_only, held[k:k + 6])
            errors.append(np.linalg.norm(refit.fun.reshape(-1, 3), axis=1).max() * 1e3)
        print('  leave-one-park-out, worst position error on the held-out park [mm]: %s'
              % ' '.join('%.1f' % e for e in errors))

    print('  consistency checks:')
    if len(bases) == 2:
        pair = [np.linalg.norm(o.trackers[bases[0]][:3, 3] - o.trackers[bases[1]][:3, 3])
                for o in observations]
        solved = np.linalg.norm(mounts[bases[0]] - mounts[bases[1]])
        print('    chassis pair distance: measured %.1f mm (spread %.1f mm over the run), '
              'solved %.1f mm'
              % (np.median(pair) * 1e3, (max(pair) - min(pair)) * 1e3, solved * 1e3))

    # Assemble X (tool link in gripper tracker frame) and Y (base link in chassis tracker frame).
    r_x = rotations[gripper]  # tool link in the gripper tracker's frame
    x = make_pose(r_x, -r_x @ mounts[gripper])
    ys = {}
    for ref in bases:
        r_y = rotations[ref]
        ys[ref] = make_pose(r_y, -r_y @ mounts[ref])
    return x, ys


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------

def tracker_link_name(serial):
    return 'tracker_' + serial.lower().replace('-', '_')


def urdf_joint(link, serial, link_t_tracker):
    name = tracker_link_name(serial)
    xyz = ' '.join('%.6f' % v for v in link_t_tracker[:3, 3])
    rpy = ' '.join('%.6f' % v for v in rpy_from_rotation(link_t_tracker[:3, :3]))
    return ('<joint name="%s_joint" type="fixed">\n'
            '  <parent link="%s"/>\n'
            '  <child link="%s"/>\n'
            '  <origin xyz="%s" rpy="%s"/>\n'
            '</joint>\n'
            '<link name="%s"/>' % (name, link, name, xyz, rpy, name))


def yaml_entry(serial, frame, tracker_t_link):
    return {
        'serial': serial,
        'frame': frame,
        'xyz': [round(float(v), 6) for v in tracker_t_link[:3, 3]],
        'rpy': [round(v, 6) for v in rpy_from_rotation(tracker_t_link[:3, :3])],
        'quaternion': [round(v, 6) for v in quat_xyzw(tracker_t_link[:3, :3])],
    }


def measurement_frame(prefix, serial, link):
    """
    Name the frame a tracker's estimate of `link` is published as in robot_frames.yaml.

    It must be unique per tracker: two chassis trackers both pointing at base_link would give
    that frame two parents, which TF does not allow.
    """
    return '%s%s/%s' % (prefix, serial, link)


def report(x, ys, gripper, bases, observations, args):
    mounts = [(gripper, args.tool_frame, x)] + [(ref, args.base_frame, ys[ref]) for ref in bases]

    print('\nMounts (tracker -> link): paste under `trackers:` in robot_frames.yaml; each tracker '
          'gets its own frame')
    for serial, frame, pose in mounts:
        frame_name = measurement_frame(args.frame_prefix, serial, frame)
        print('  %-14s -> %-30s %s' % (serial, frame_name, format_pose(pose)))
    print('\nURDF fixed joints (link -> tracker):')
    for serial, frame, pose in mounts:
        joint = urdf_joint(frame, serial, invert(pose))
        print('\n'.join('  ' + line for line in joint.split('\n')))

    document = {
        'trackers': [yaml_entry(serial, measurement_frame(args.frame_prefix, serial, frame), pose)
                     for serial, frame, pose in mounts],
        'urdf': '\n'.join(urdf_joint(frame, serial, invert(pose))
                          for serial, frame, pose in mounts),
        'quality': {
            'pauses': len(observations),
            'source': args.session or args.bag or 'live',
            'calibration': args.calibration if args.session else 'as published on tf',
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
        },
    }
    os.makedirs(os.path.dirname(args.output) or '.', exist_ok=True)
    with open(args.output, 'w') as handle:
        handle.write('# Tracker mounting offsets solved by calibrate_tracker_mounts.\n'
                     '# `trackers` is tracker (parent) -> link (child), the direction '
                     'robot_frames.yaml wants;\n# `urdf` is the inverse, ready for a fixed joint '
                     'under that link.\n')
        yaml.safe_dump(document, handle, sort_keys=False, default_flow_style=None)
    print('\nWritten to %s' % args.output)


# ---------------------------------------------------------------------------
# Self test: synthetic sweep with known mounts, run through the whole pipeline
# ---------------------------------------------------------------------------

def random_pose(rng, max_angle, max_translation):
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    rotation = Rotation.from_rotvec(axis * rng.uniform(0.0, max_angle)).as_matrix()
    return make_pose(rotation, rng.uniform(-max_translation, max_translation, 3))


def perturb(rng, pose, sigma_m, sigma_rad):
    noise = make_pose(Rotation.from_rotvec(rng.normal(0.0, sigma_rad, 3)).as_matrix(),
                      rng.normal(0.0, sigma_m, 3))
    return pose @ noise


def self_test(args):
    rng = np.random.default_rng(7)
    gripper, bases = 'LHR-GRIP', ['LHR-BASE1', 'LHR-BASE2']
    x_true = random_pose(rng, 3.0, 0.1)
    y_true = {bases[0]: random_pose(rng, 3.0, 0.5), bases[1]: random_pose(rng, 3.0, 0.5)}
    world_t_base1 = random_pose(rng, 3.0, 2.0)
    world_t_base_link = world_t_base1 @ y_true[bases[0]]
    world_t = {bases[0]: world_t_base1, bases[1]: world_t_base_link @ invert(y_true[bases[1]])}
    arm_poses = [random_pose(rng, 2.5, 0.3) for _ in range(24)]

    samples = Samples(args.still_speed, args.still_rate)
    serials = [gripper] + bases
    t, previous = 0.0, None

    bias = {s: np.eye(4) for s in serials}

    def emit(t, fk):
        # 1 mm / 1 mrad of jitter per sample, plus a per-pause orientation bias of ~0.5 deg
        # (`bias`): what a lighthouse tracker does -- its position is good, its orientation
        # absorbs the base station inconsistency at that spot.
        world_t_grip = world_t_base_link @ fk @ invert(x_true)
        trackers = {gripper: perturb(rng, world_t_grip @ bias[gripper], 0.001, 0.001)}
        for ref in bases:
            trackers[ref] = perturb(rng, world_t[ref] @ bias[ref], 0.001, 0.001)
        samples.add(t, trackers, perturb(rng, fk, 0.0005, 0.0005), serials)

    for fk in arm_poses:
        bias = {s: perturb(rng, np.eye(4), 0.0, 0.009) for s in serials}
        if previous is not None:
            slerp = Slerp([0.0, 1.0], Rotation.from_matrix([previous[:3, :3], fk[:3, :3]]))
            for tau in np.arange(0.0, 1.0, 1.0 / args.rate):
                t += 1.0 / args.rate
                blend = make_pose(slerp(tau).as_matrix(),
                                  previous[:3, 3] * (1 - tau) + fk[:3, 3] * tau)
                emit(t, blend)
        for _ in range(int(3.0 * args.rate)):
            t += 1.0 / args.rate
            emit(t, fk)
        previous = fk

    observations = find_windows(samples, args)
    args.gripper_tracker, args.base_trackers = None, None
    gripper_est, bases_est = assign_roles(observations, args)
    group_parks(observations, bases_est)
    observations, repeats = drop_repeats(observations)
    print('self test: %d synthetic pauses, %d recovered (%d repeats dropped)'
          % (len(arm_poses), len(observations), repeats))
    x, ys = solve(observations, gripper_est, bases_est, args)

    failures = 0
    for name, est, true in [(gripper, x, x_true)] + [(r, ys[r], y_true[r]) for r in bases]:
        dist, angle = pose_difference(est, true)
        # The per-pause orientation bias (0.5 deg) averages down to a few mrad over 24 pauses,
        # and a chassis mount half a metre from base_link turns that into a few mm.
        good = dist < 0.004 and angle < 0.006
        failures += not good
        print('  %-10s recovered to %.2f mm %.2f mrad  %s' % (
            name, dist * 1e3, angle * 1e3, 'ok' if good else 'FAIL'))
    ok = failures == 0 and len(observations) == len(arm_poses) and gripper_est == gripper
    print('self test %s' % ('PASSED' if ok else 'FAILED'))
    return 0 if ok else 1


# ---------------------------------------------------------------------------

def parse_args(argv):
    parser = argparse.ArgumentParser(
        description=__doc__.split('\n\n')[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split('Usage:')[0].split('\n', 2)[2])
    source = parser.add_argument_group('input')
    source.add_argument('--bag', help='solve from a rosbag2 recording instead of live topics')
    source.add_argument('--session', metavar='DIR',
                        help='solve from a record_session folder: robot tree from its bag/, '
                             'tracker poses replayed from its session.rec (see above)')
    source.add_argument('--calibration', default=DEFAULT_CALIBRATION,
                        help='lighthouse calibration for the --session replay '
                             '(default: the installed one)')
    source.add_argument('--poses', metavar='FILE',
                        help='with --session: reuse this libsurvive_replay output instead of '
                             'replaying')
    source.add_argument('--replay', metavar='BIN', help='path to libsurvive_replay')
    source.add_argument('--duration', type=float, default=0.0,
                        help='live: stop after this many seconds (default: on ENTER)')
    source.add_argument('--tf-topics', nargs='+', default=['/tf'],
                        help='topics carrying both the tracker and the robot transforms')
    source.add_argument('--tf-static-topics', nargs='+', default=['/tf_static'])
    frames = parser.add_argument_group('frames')
    frames.add_argument('--gripper-tracker', metavar='SERIAL')
    frames.add_argument('--base-trackers', nargs=2, metavar='SERIAL')
    frames.add_argument('--world-frame', default='libsurvive_world')
    frames.add_argument('--base-frame', default='base_link',
                        help='robot link the chassis trackers are bolted to')
    frames.add_argument('--tool-frame', default='arm_end_link',
                        help='robot link the gripper tracker is bolted to')
    frames.add_argument('--frame-prefix', default='lighthouse/',
                        help='prefix of the per-tracker frames written for robot_frames.yaml, '
                             'e.g. lighthouse/LHR-AAAA/base_link')
    tuning = parser.add_argument_group('pause detection')
    tuning.add_argument('--rate', type=float, default=20.0, help='sampling rate [Hz]')
    tuning.add_argument('--max-age', type=float, default=0.25,
                        help='a tracker pose older than this is treated as missing [s]')
    tuning.add_argument('--still-speed', type=float, default=0.01, help='[m/s]')
    tuning.add_argument('--still-rate', type=float, default=0.03, help='[rad/s]')
    tuning.add_argument('--min-still', type=float, default=1.5,
                        help='a pause has to last at least this long [s]')
    tuning.add_argument('--settle', type=float, default=0.3,
                        help='trimmed from both ends of every pause [s]')
    tuning.add_argument('--min-pauses', type=int, default=8)
    parser.add_argument('--output', default=DEFAULT_OUTPUT)
    parser.add_argument('--self-test', action='store_true',
                        help='run on a synthetic sweep with known mounts and check recovery')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if args.self_test:
        return self_test(args)

    sink = TransformSink(args.world_frame, cache_seconds=36000.0)
    if args.session:
        samples = collect_session(args, sink)
    elif args.bag:
        samples = collect_bag(args, sink)
    else:
        samples = collect_live(args, sink)

    unsteady = []
    observations = find_windows(samples, args, unsteady)
    if not observations:
        raise SystemExit('no pause with every tracker in view and the arm still; %d discarded '
                         'for not holding still' % len(unsteady))
    gripper, bases = assign_roles(observations, args)
    parks = group_parks(observations, bases)
    observations, repeats = drop_repeats(observations)
    print('\n%d pauses usable at %d park(s) of the base (%d repeats of an earlier arm pose '
          'dropped, %d discarded for not holding still)'
          % (len(observations), parks, repeats, len(unsteady)))
    if len(observations) < args.min_pauses:
        raise SystemExit(
            'need at least %d pauses with every tracker in view and the arm still; got %d. '
            'Hold each pose longer than --min-still, and check the tracker and fk columns '
            'in the live status.' % (args.min_pauses, len(observations)))

    x, ys = solve(observations, gripper, bases, args)
    report(x, ys, gripper, bases, observations, args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
