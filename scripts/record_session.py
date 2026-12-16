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

"""
Guide an operator through a scripted libsurvive test session and record everything.

One session folder ends up holding:
  session.rec                  raw libsurvive stream (light + IMU), replayable offline with
                               any filter flags -- this is what parameter tuning runs on
  lighthouse_calibration.json  the calibration the driver ran against
  bag/                         rosbag2 (mcap) with tf, tracker IMU/velocity, joint states,
                               base/arm/flipper commands and controller states, robot IMU,
                               and /recording/phase markers
  driver.log, bag.log          console output of both processes
  manifest.yaml                phase start/end times, base station visibility at start,
                               driver flags, notes

The script starts the driver itself (with --record appended), waits for trackers, checks
from the growing .rec that every calibrated base station is actually seen by every tracker,
starts the bag, then walks through the phases: it shows the instruction, waits for Enter,
publishes the phase name on /recording/phase, counts down, and inserts a 5 s "hold" after
each phase so every transition has a still stretch.

Usage:
    python3 scripts/record_session.py                # full session into ~/bags/<timestamp>
    python3 scripts/record_session.py --skip lap,occlusion
    python3 scripts/record_session.py --dry-run --duration-scale 0.05   # rehearse the flow
    python3 scripts/record_session.py --profile calib --stops 12          # calibration recording
    python3 scripts/record_session.py --profile mounts                    # tracker mount sweep
"""

import argparse
import datetime
import hashlib
import importlib.util
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

PHASE_TOPIC = '/recording/phase'
HOLD_SECONDS = 5.0
TRACKING_FRAME = 'libsurvive_world'

# The driver's own topics. Add the robot's topics with --topics / --topic-regex, e.g.
#   --topics /tf /tf_static /recording/phase /libsurvive/imu /libsurvive/velocity \
#            /libsurvive/cfg /my_robot/joint_states /my_robot/cmd_vel
#   --topic-regex '/my_robot/.*_controller/(commands|joint_trajectory|controller_state)'
DEFAULT_TOPICS = [
    '/tf', '/tf_static', PHASE_TOPIC,
    '/libsurvive/imu', '/libsurvive/velocity', '/libsurvive/cfg',
]
DEFAULT_TOPIC_REGEX = ''

# name, suggested seconds (None = until Enter), instruction
PHASES = [
    ('idle_fan_off', 30, 'Everything still. Fan OFF. Arm parked.'),
    ('idle_fan_on', 30, 'Everything still. Fan ON (leave it on from here).'),
    ('drive_hard', 40,
     'Drive ~2 m forward and back, accelerate and brake HARD. Repeat. Arm parked.'),
    ('drive_gentle', 40, 'Same drive, GENTLE ramps.'),
    ('turn', 30, 'Turn in place, both directions.'),
    ('flippers_free', 30, 'Move the flippers without ground contact, chassis still.'),
    ('flippers_ground', 30, 'Move the flippers on the ground so the chassis tilts.'),
    ('arm_fast', 40, 'Move the arm at normal speed through its workspace. Chassis still.'),
    ('arm_slow', 40, 'Move the arm VERY slowly, 1 to 2 cm/s. Chassis still.'),
    ('occlusion', 30,
     'Park the arm where it shadows a chassis tracker from a base station. Hold.'),
    ('lap', None, 'Slow lap of the workspace: pause 15 s at 6 to 8 spots, include a run along a '
                  'wall and the two floor marks. Press Enter when back.'),
    ('return_home', 30, 'Park exactly on the start mark. Everything still.'),
]


def calibration_profile(stops):
    """Build the phases: validation (never seen by the solver), then calibration stops."""
    phases = [
        ('idle', 30, 'Everything still, arm parked.'),
        ('lap', None, 'VALIDATION lap: pause 15 s at 6 to 8 spots you did not use for calibration '
                      'before, include the far corners. Press Enter when back.'),
        ('return_home', 20, 'Park on the start mark, everything still.'),
    ]
    for k in range(1, stops + 1):
        phases.append((f'calib{k:02d}_low', 5,
                       f'CALIBRATION stop {k}/{stops}: park at a NEW spot (spread over the whole '
                       "room, include the edges of each station's fan and directly under a "
                       'station). Arm parked, everything still.'))
        phases.append((f'calib{k:02d}_high', 5,
                       'Raise the gripper tracker as HIGH as the arm allows, then hold still.'))
    return phases


def mounts_profile():
    """One arm sweep with the base parked, for calibrate_tracker_mounts --session."""
    return [
        ('idle', 10, 'Base parked where all three trackers see at least two base stations. Arm '
                     'parked, everything still.'),
        ('sweep', None,
         'MOUNT sweep, base must NOT move: put the arm in 20 to 40 poses, hold each '
         '~3 s. Vary reach AND orientation: gripper pointing up, forward, sideways, '
         'wrist rolled, high and low. Keep the gripper tracker in view. Press Enter '
         'when done.'),
        ('sweep2', None, 'Optional second park: drive 1 to 2 m, then 8 to 10 more poses the same '
                         'way. Press Enter when done (or right away to skip).'),
    ]


def now_iso():
    return datetime.datetime.now().isoformat(timespec='milliseconds')


def poll_key(timeout):
    """Return a stripped input line if one arrives within timeout seconds, else None."""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None
    line = sys.stdin.readline()
    return line.strip() if line else ''


def filter_profiles():
    """Return the filter profiles libsurvive_ros2.launch.py offers (name -> libsurvive flags)."""
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('libsurvive_ros2'), 'launch',
                        'libsurvive_ros2.launch.py')
    spec = importlib.util.spec_from_file_location('lsl', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.FILTER_PROFILES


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


def other_driver_pids():
    """Return the PIDs of libsurvive driver processes that are not children of this script."""
    try:
        out = subprocess.run(['pgrep', '-f', 'libsurvive_ros2_node|libsurvive_ros2::Component'],
                             capture_output=True, text=True).stdout.split()
    except FileNotFoundError:
        return []
    return [int(pid) for pid in out if int(pid) not in (os.getpid(), os.getppid())]


def rec_has_light(rec_path):
    """Check that the recording has sweep lines, i.e. our driver really owns the trackers."""
    try:
        with open(rec_path, 'rb') as fh:
            fh.seek(0, os.SEEK_END)
            fh.seek(max(0, fh.tell() - (1 << 20)))
            return b' B ' in fh.read()
    except FileNotFoundError:
        return False


def calibration_channels(path):
    """Channels (libsurvive 'mode') of every base station with a locked pose."""
    text = open(path).read()
    channels = set()
    for block in re.split(r'"lighthouse\d+":\{', text)[1:]:
        if re.search(r'"PositionSet":"1"', block):
            mode = re.search(r'"mode":"(\d+)"', block)
            if mode:
                channels.add(mode.group(1))
    return channels


def rec_visibility(rec_path, window_s=3.0):
    """Distinct sensors per (tracker serial, channel) over the last window_s of the .rec."""
    names = {}
    with open(rec_path, 'rb') as fh:
        head = fh.read(1 << 20).decode(errors='replace')
        fh.seek(0, os.SEEK_END)
        size = fh.tell()
        fh.seek(max(0, size - (8 << 20)))
        tail = fh.read().decode(errors='replace').split('\n')[1:]
    for line in head.split('\n'):
        p = line.split(' ', 3)
        if len(p) > 3 and p[2] == 'CONFIG':
            m = re.search(r'"device_serial_number":\s*"([^"]+)"', p[3])
            if m:
                names[p[1]] = m.group(1)
    latest = 0.0
    hits = []
    for line in tail:
        p = line.split()
        if len(p) >= 5 and p[2] == 'B':
            t = float(p[0])
            latest = max(latest, t)
            hits.append((t, names.get(p[1], p[1]), p[3], p[4]))
    seen = {}
    for t, dev, ch, sensor in hits:
        if t >= latest - window_s:
            seen.setdefault((dev, ch), set()).add(sensor)
    return seen, latest


class Session(Node):
    def __init__(self):
        super().__init__('record_session')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.phase_pub = self.create_publisher(String, PHASE_TOPIC, latched)
        self.phase = 'startup'
        self.trackers = {}  # serial -> pose count
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.create_timer(1.0, self.republish)

    def on_tf(self, msg):
        for tf in msg.transforms:
            if tf.header.frame_id == TRACKING_FRAME and tf.child_frame_id.startswith('LHR-'):
                self.trackers[tf.child_frame_id] = self.trackers.get(tf.child_frame_id, 0) + 1

    def set_phase(self, name):
        self.phase = name
        self.republish()

    def republish(self):
        self.phase_pub.publish(String(data=self.phase))


def spawn(cmd, log_path):
    log = open(log_path, 'w')
    # stdin must not be the terminal: ros2 bag record pauses on SPACE and would otherwise
    # steal the operator's keypresses meant for this script (and silently stop recording).
    return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)


def stop(proc, name, timeout=20.0):
    if proc is None or proc.poll() is not None:
        return
    print(f'  stopping {name} ...')
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        print(f'  {name} did not exit on SIGINT, sending SIGTERM')
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(10)


def visibility_check(rec_path, expected, node):
    """
    Print who sees what.

    A tracker cannot see stations behind the robot body or below its own horizon, so the
    realistic requirement is: every calibrated station is seen well (5+ sensors) by at least
    one tracker, which proves it is on, and every tracker sees at least two stations well,
    which is what keeps its geometry out of the single-station case.
    """
    try:
        seen, latest = rec_visibility(rec_path)
    except FileNotFoundError:
        print('  no .rec yet')
        return False
    trackers = sorted(node.trackers) or sorted({k[0] for k in seen})
    channels = sorted(expected | {k[1] for k in seen})
    print(f'  distinct sensors seen per base station channel, last 3 s (rec t={latest:.1f}):')
    print('    tracker        ' + ''.join(f'  ch{c:>2}' for c in channels) + '   good stations')
    ok = True
    good_by_channel = {c: 0 for c in channels}
    for tr in trackers:
        row = f'    {tr:14s} '
        good = 0
        for c in channels:
            n = len(seen.get((tr, c), ()))
            row += f' {n:4d} '
            if n >= 5:
                good += 1
                good_by_channel[c] += 1
        verdict = 'OK' if good >= 2 else ('!! single station' if good == 1 else '!! none')
        ok &= good >= 2
        print(row + f'   {good}  {verdict}')
    dead = [c for c in sorted(expected) if good_by_channel.get(c, 0) == 0]
    if dead:
        ok = False
        print(f'  !! calibrated channel(s) {dead} not seen well by any tracker: base station off, '
              'asleep, or out of view')
    if ok:
        print('  OK: all stations confirmed on, every tracker has two or more stations')
    return ok


def run_phase(node, name, seconds, text, scale, manifest, session_start):
    print(f'\n=== {name}  ({"until Enter" if seconds is None else f"{seconds * scale:.0f} s"})')
    print(f'    {text}')
    node.set_phase('prep')
    print('    press Enter to start (s = skip, q = finish session) ... ', end='', flush=True)
    while True:
        key = poll_key(1.0)
        if key is None:
            continue
        if key.lower() == 's':
            print('skipped')
            return True
        if key.lower() == 'q':
            print('finishing')
            return False
        break
    start = time.time()
    node.set_phase(name)
    print(f'    started at t+{start - session_start:6.1f} s')
    end_at = None if seconds is None else start + seconds * scale
    while True:
        remaining = None if end_at is None else end_at - time.time()
        if remaining is not None and remaining <= 0:
            break
        if remaining is None:
            label = f'{time.time() - start:5.0f} s elapsed'
        else:
            label = f'{remaining:4.0f} s left'
        print(f'\r    {name}: {label}   (Enter = end now, q = finish session)   ',
              end='', flush=True)
        key = poll_key(1.0)
        if key is not None:
            print()
            if key.lower() == 'q':
                node.set_phase('hold')
                manifest['phases'].append({'name': name, 'start': start, 'end': time.time()})
                return False
            break
    print()
    end = time.time()
    manifest['phases'].append({'name': name, 'start': start, 'end': end})
    node.set_phase('hold')
    hold = HOLD_SECONDS * scale
    print(f'    HOLD: keep everything still for {hold:.0f} s ...', end='', flush=True)
    time.sleep(hold)
    manifest['phases'].append({'name': 'hold', 'start': end, 'end': time.time()})
    print(' done')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', default=os.path.expanduser('~/bags'),
                        help='parent folder; the session goes into <out>/libsurvive_<timestamp>')
    parser.add_argument('--calibration', default=os.path.expanduser(
        '~/.config/libsurvive/lighthouse_calibration.json'))
    parser.add_argument('--filter-profile', default='default',
                        help="the launch file's filter_profile: 'default' or 'high_vibration'")
    parser.add_argument('--driver-args', default='',
                        help='extra libsurvive flags for the driver, after the filter profile')
    parser.add_argument('--launch-arg', action='append', default=[],
                        help='extra key:=value for libsurvive_ros2.launch.py, repeatable')
    parser.add_argument('--topics', nargs='*', default=DEFAULT_TOPICS,
                        help='topics to record; ones that do not exist yet are picked up when '
                             'they appear')
    parser.add_argument('--topic-regex', default=DEFAULT_TOPIC_REGEX,
                        help='additionally record every topic matching this regex ("" for none)')
    parser.add_argument('--profile', choices=('test', 'calib', 'mounts'), default='test',
                        help='test: the tracking test phases; calib: a validation lap followed by '
                             'calibration stops for calibrate_from_recording')
    parser.add_argument('--stops', type=int, default=12,
                        help='number of calibration stops in the calib profile')
    parser.add_argument('--skip', default='', help='comma separated phase names to leave out')
    parser.add_argument('--duration-scale', type=float, default=1.0,
                        help='multiply every suggested duration, e.g. 0.05 to rehearse')
    parser.add_argument('--attach', action='store_true',
                        help='do not start the driver; use the one already running (no .rec, '
                             'no visibility check unless --rec points at its recording)')
    parser.add_argument('--rec', default=None,
                        help="with --attach: path of the running driver's .rec")
    parser.add_argument('--dry-run', action='store_true',
                        help='no driver, no bag, no checks; '
                             'just walk the phases and publish markers')
    args = parser.parse_args()

    args.calibration = os.path.abspath(os.path.expanduser(args.calibration))
    profiles = filter_profiles()
    if args.filter_profile not in profiles:
        parser.error(f'--filter-profile must be one of {", ".join(sorted(profiles))}')
    # The flags the driver runs with in locked mode (besides -c and --disable-calibrate). The
    # offline replays read them back from the manifest so they filter like the live driver did.
    _, unsafe = replay_safe_flags(args.driver_args)
    if unsafe:
        parser.error('--driver-args must only hold filter flags (the calibration, recording and '
                     f'calibration mode are set by this script); remove: {unsafe}')
    driver_args = ' '.join(f for f in (profiles[args.filter_profile], args.driver_args) if f)

    stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    session = os.path.join(args.out, f'libsurvive_{stamp}')
    os.makedirs(session, exist_ok=True)
    rec_path = args.rec or os.path.join(session, 'session.rec')
    skip = {s.strip() for s in args.skip.split(',') if s.strip()}
    manifest = {'session': session, 'profile': args.profile, 'started': now_iso(),
                'started_epoch': time.time(),
                'filter_profile': args.filter_profile,
                'driver_args': driver_args, 'rec': rec_path, 'bag': os.path.join(session, 'bag'),
                'topics': args.topics, 'topic_regex': args.topic_regex, 'phases': [],
                'dry_run': args.dry_run}
    print(f'session folder: {session}')

    expected = set()
    if not args.dry_run:
        if os.path.isfile(args.calibration):
            shutil.copyfile(args.calibration, os.path.join(session, 'lighthouse_calibration.json'))
            expected = calibration_channels(args.calibration)
            manifest['calibration'] = {
                'path': args.calibration,
                'sha256': hashlib.sha256(open(args.calibration, 'rb').read()).hexdigest(),
                'channels': sorted(expected)}
            print(f'calibration: {len(expected)} locked base station(s) '
                  f'on channels {sorted(expected)}')
        else:
            print(f'warning: no calibration at {args.calibration}; '
                  'the world frame will not be locked')

    rclpy.init()
    node = Session()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    driver = bag = None
    try:
        if not args.dry_run and not args.attach:
            others = other_driver_pids()
            if others:
                print(f'a libsurvive driver is already running (pid {others}). It holds the USB '
                      'trackers, so a second one would record nothing. Stop it (it is probably '
                      'part of your robot launch) and run again, or use --attach.')
                return 1
            flags = f'{args.driver_args} --record {rec_path}'.strip()
            cmd = ['ros2', 'launch', 'libsurvive_ros2', 'libsurvive_ros2.launch.py',
                   f'calibration:={args.calibration}',
                   f'filter_profile:={args.filter_profile}',
                   f'driver_extra_args:={flags}'] + args.launch_arg
            print('starting driver:', ' '.join(cmd))
            driver = spawn(cmd, os.path.join(session, 'driver.log'))

        if not args.dry_run:
            print('waiting for trackers on /tf and light in the recording ...', end='', flush=True)
            deadline = time.time() + 60
            driver_log = os.path.join(session, 'driver.log')
            while time.time() < deadline:
                if driver is not None and driver.poll() is not None:
                    print('\ndriver exited, see driver.log')
                    return 1
                if driver is not None and os.path.isfile(driver_log) and \
                        'LIBUSB_ERROR_BUSY' in open(driver_log, errors='replace').read():
                    print('\nthe driver could not claim the trackers (LIBUSB_ERROR_BUSY): another '
                          'libsurvive instance owns them. Stop it and run again, or use --attach.')
                    return 1
                if node.trackers and (args.attach and not args.rec or rec_has_light(rec_path)):
                    break
                time.sleep(0.5)
            else:
                print(f'\ntimed out: trackers on /tf: {sorted(node.trackers) or "none"}, light in '
                      f'recording: {rec_has_light(rec_path)}. See driver.log')
                return 1
            print(f' {sorted(node.trackers)}')
            time.sleep(4.0)  # let the .rec fill
            while True:
                ok = visibility_check(rec_path, expected, node) if (expected or args.rec) else True
                if ok:
                    prompt = 'Enter = continue, c = check again, q = abort: '
                else:
                    prompt = ('NOT OK. Fix and press c to check again, '
                              'Enter to continue anyway, q to abort: ')
                key = None
                print('  ' + prompt, end='', flush=True)
                while key is None:
                    key = poll_key(1.0)
                print()
                if key.lower() == 'q':
                    return 1
                if key.lower() == 'c':
                    time.sleep(3.0)
                    continue
                manifest['visibility_ok_at_start'] = ok
                break

            cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', manifest['bag']]
            if args.topic_regex:
                cmd += ['-e', args.topic_regex]
            cmd += ['--topics'] + args.topics
            print('starting bag:', ' '.join(cmd))
            bag = spawn(cmd, os.path.join(session, 'bag.log'))
            time.sleep(3.0)
            if bag.poll() is not None:
                print(f'ros2 bag record exited with code {bag.returncode}; see '
                      f'{os.path.join(session, "bag.log")}')
                return 1

        session_start = time.time()
        phases = {'calib': calibration_profile(args.stops), 'mounts': mounts_profile()}.get(
            args.profile, PHASES)
        for name, seconds, text in phases:
            if name in skip:
                continue
            if not run_phase(node, name, seconds, text, args.duration_scale, manifest,
                             session_start):
                break
        node.set_phase('done')
        print('\nnotes for the manifest (one line, Enter for none): ', end='', flush=True)
        manifest['notes'] = poll_key(600) or ''
    except KeyboardInterrupt:
        print('\ninterrupted')
    finally:
        stop(bag, 'bag')
        stop(driver, 'driver')
        manifest['ended'] = now_iso()
        manifest['trackers'] = dict(sorted(node.trackers.items()))
        with open(os.path.join(session, 'manifest.yaml'), 'w') as fh:
            yaml.safe_dump(manifest, fh, sort_keys=False)
        print(f'manifest written: {os.path.join(session, "manifest.yaml")}')
        executor.shutdown()
        spinner.join(5.0)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
