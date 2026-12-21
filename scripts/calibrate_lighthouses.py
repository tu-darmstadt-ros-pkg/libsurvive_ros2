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
Guided base station calibration for libsurvive.

Base station poses define the libsurvive_world frame, so an unconverged calibration shows up
as trackers jumping whenever libsurvive's global scene solver re-solves. This script runs one
deliberate calibration session, shows live convergence, and only installs the result as the
locked calibration if it passes.

libsurvive rewrites its config file on every base station pose update, so this script reads
progress straight out of that file -- no extra instrumentation is needed.

Usage:
    ros2 run libsurvive_ros2 calibrate_lighthouses
"""

import argparse
from collections import deque
import datetime
import math
import os
import re
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import time

DEFAULT_DIR = os.path.join(os.path.expanduser('~'), '.config', 'libsurvive')
DEFAULT_CALIBRATION = os.path.join(DEFAULT_DIR, 'lighthouse_calibration.json')
DEFAULT_WORKING = os.path.join(DEFAULT_DIR, 'calibration_in_progress.json')
DEFAULT_ARCHIVE = os.path.join(DEFAULT_DIR, 'archive')

# libsurvive's config file is not valid JSON: the top level has no braces and the
# "lighthouseN":{...} groups are not comma separated. Parse it with regexes instead.
LH_BLOCK_RE = re.compile(r'"lighthouse(\d+)"\s*:\s*\{(.*?)^\}', re.S | re.M)

# The global scene solver logs its angular bin counts when it shuts down:
#   Coverage <lighthouse>.<axis>   n n n n n
COVERAGE_RE = re.compile(r'Coverage (\d+)\.(\d+)\s+((?:\s*\d+)+)')

# Each rotor sweeps about +/-60 deg, split into 5 bins by driver_global_scene_solver.c.
BIN_LABELS = ('-60..-36', '-36..-12', ' -12..12', '  12..36', '  36..60')


def parse_scalar(block, key):
    """Return a "key":"value" entry from a config block, or None."""
    match = re.search(r'"%s"\s*:\s*"([^"]*)"' % re.escape(key), block)
    return match.group(1) if match else None


def parse_array(block, key):
    """Return a "key":["1","2",...] entry from a config block as floats, or None."""
    match = re.search(r'"%s"\s*:\s*\[([^\]]*)\]' % re.escape(key), block)
    if not match:
        return None
    try:
        return [float(v.strip().strip('"')) for v in match.group(1).split(',') if v.strip()]
    except ValueError:
        return None


class Lighthouse:
    """One base station as described by the libsurvive config file."""

    def __init__(self, index, block):
        self.index = index
        self.id = parse_scalar(block, 'id')
        self.mode = parse_scalar(block, 'mode')
        self.position_set = parse_scalar(block, 'PositionSet') == '1'
        self.ootx_set = parse_scalar(block, 'OOTXSet') == '1'
        self.pose = parse_array(block, 'pose')
        variance = parse_array(block, 'variance')
        # variance is [Pos(3), AxisAngleRot(3)] taken from the Kalman covariance diagonal.
        self.var_pos = variance[:3] if variance and len(variance) >= 6 else None
        self.var_rot = variance[3:6] if variance and len(variance) >= 6 else None

    @property
    def sigma_pos_mm(self):
        """Per-axis position standard deviation in millimetres."""
        if not self.var_pos:
            return None
        return [math.sqrt(max(v, 0.0)) * 1e3 for v in self.var_pos]

    @property
    def sigma_rot_mrad(self):
        """Per-axis rotation standard deviation in milliradians."""
        if not self.var_rot:
            return None
        return [math.sqrt(max(v, 0.0)) * 1e3 for v in self.var_rot]


def read_calibration(path):
    """Parse a libsurvive config file into {index: Lighthouse}. Empty on a torn or absent read."""
    try:
        with open(path, 'r') as handle:
            text = handle.read()
    except OSError:
        return {}
    result = {}
    for match in LH_BLOCK_RE.finditer(text):
        try:
            lighthouse = Lighthouse(int(match.group(1)), match.group(2))
        except (ValueError, TypeError):
            continue
        if lighthouse.id:
            result[lighthouse.index] = lighthouse
    return result


def set_global_entry(text, key, value):
    """Insert or replace a top level "key":"value" entry in a libsurvive config file."""
    pattern = re.compile(r'^"%s"\s*:\s*"[^"]*",?\n' % re.escape(key), re.M)
    text = pattern.sub('', text)
    # The head section is comma terminated up to the last entry, so prepending is always valid.
    return '"%s":"%s",\n' % (key, value) + text


def archive_existing(paths, archive_dir, keep=False):
    """
    Move (or with keep=True, copy) existing calibration files aside, timestamped.

    Returns what was archived as [(source, destination)].
    """
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    os.makedirs(archive_dir, exist_ok=True)
    moved = []
    for path in paths:
        if not os.path.isfile(path):
            continue
        name = '%s.%s' % (os.path.basename(path), stamp)
        destination = os.path.join(archive_dir, name)
        if keep:
            shutil.copy2(path, destination)
        else:
            shutil.move(path, destination)
        moved.append((path, destination))
    return moved


def install_atomically(text, path):
    """Write text to path through a temporary file, so path is never missing or partial."""
    directory = os.path.dirname(path) or '.'
    os.makedirs(directory, exist_ok=True)
    handle, temporary = tempfile.mkstemp(
        prefix='.%s.' % os.path.basename(path), suffix='.tmp', dir=directory)
    try:
        with os.fdopen(handle, 'w') as out:
            out.write(text)
            out.flush()
            os.fsync(out.fileno())
        os.replace(temporary, path)
    except BaseException:
        if os.path.exists(temporary):
            os.remove(temporary)
        raise


class LogWatcher:
    """Counts the libsurvive solver events that appear in the launch log."""

    PATTERNS = (
        ('scenes', re.compile(r'Adding scene \(')),
        ('solves', re.compile(r'Global solve with')),
        ('acquired', re.compile(r'Position found for LH')),
        ('failures', re.compile(r'MPFIT status failure')),
    )

    # Which base station is the fixed gauge, and (at -v 100) how many measurements each
    # contributed to the most recent scene -- i.e. which ones actually saw the tracker.
    REFERENCE_RE = re.compile(r'Using LH (\d+) \(([0-9a-f]+)\) as reference lighthouse')
    SCENE_LH_RE = re.compile(r'Scene .*? (\d+) for lh (\d+)')
    RESIDUAL_RE = re.compile(r'MPFIT success [0-9.eE+-]+/[0-9.eE+-]+/([0-9.eE+-]+)')

    def __init__(self, path):
        self.path = path
        self.counts = {name: 0 for name, _ in self.PATTERNS}
        self.reference = None
        self.seen = {}
        self.residual = None
        self._offset = 0

    def poll(self):
        """Consume any log text written since the last call."""
        try:
            with open(self.path, 'r', errors='replace') as handle:
                handle.seek(self._offset)
                chunk = handle.read()
                self._offset = handle.tell()
        except OSError:
            return
        for line in chunk.splitlines():
            for name, pattern in self.PATTERNS:
                if pattern.search(line):
                    self.counts[name] += 1
            match = self.REFERENCE_RE.search(line)
            if match:
                self.reference = int(match.group(2), 16)
            match = self.SCENE_LH_RE.search(line)
            if match:
                self.seen[int(match.group(2))] = int(match.group(1))
            match = self.RESIDUAL_RE.search(line)
            if match:
                self.residual = float(match.group(1))


class StabilityTracker:
    """Tracks how far each base station pose has moved over a trailing time window."""

    def __init__(self, window_s):
        self.window_s = window_s
        self._samples = {}  # station index -> deque of (time, position)

    def update(self, now, lighthouses):
        for index, lighthouse in lighthouses.items():
            # A station's window only starts once its pose is solved; an unsolved one has
            # nothing to be stable about.
            if not (lighthouse.pose and lighthouse.position_set):
                self._samples.pop(index, None)
                continue
            samples = self._samples.setdefault(index, deque())
            samples.append((now, lighthouse.pose[:3]))
            # Keep the newest sample that is at least a full window old, so the samples cover
            # the whole window once it has elapsed.
            while len(samples) >= 2 and now - samples[1][0] >= self.window_s:
                samples.popleft()

    def span_s(self, index):
        samples = self._samples.get(index)
        if not samples or len(samples) < 2:
            return 0.0
        return samples[-1][0] - samples[0][0]

    def drift_mm(self, index):
        """Max displacement of one base station across its window, in millimetres."""
        samples = self._samples.get(index)
        if not samples or len(samples) < 2:
            return None
        latest = samples[-1][1]
        return max(math.dist(pos, latest) for _, pos in samples) * 1e3


def evaluate(lighthouses, stability, args, reference=None, residual=None):
    """Apply the acceptance criteria. Returns (passed, [(lighthouse, [reasons])])."""
    rows = []
    for index in sorted(lighthouses):
        lighthouse = lighthouses[index]
        reasons = []
        if not lighthouse.ootx_set:
            reasons.append('no OOTX (base station never identified)')
        if not lighthouse.position_set:
            reasons.append('pose never solved')
        # The reference base station is the gauge: its position and yaw are held fixed in
        # every solve, so it cannot drift and the optimiser never estimates an uncertainty
        # for it (survive_optimizer.c zeroes the covariance of fixed parameters). Judging it
        # by sigma or drift would be judging an artefact.
        gauge = reference is not None and int(lighthouse.id) == reference
        sigma = lighthouse.sigma_pos_mm
        if not gauge:
            if sigma is None:
                reasons.append('no variance reported')
            elif max(sigma) <= 0.0:
                reasons.append('variance never reported; the solver never converged on it')
            elif max(sigma) > args.max_sigma_mm:
                reasons.append('position sigma %.1f mm > %.1f mm'
                               % (max(sigma), args.max_sigma_mm))
            drift = stability.drift_mm(index)
            if drift is None:
                reasons.append('not enough samples to judge stability')
            elif stability.span_s(index) < stability.window_s:
                reasons.append('stable for only %.0f of %.0f s so far'
                               % (stability.span_s(index), stability.window_s))
            elif drift > args.max_drift_mm:
                reasons.append('still moving: %.1f mm over last %.0f s'
                               % (drift, stability.span_s(index)))
        rows.append((lighthouse, reasons, gauge))

    passed = bool(rows) and all(not reasons for _, reasons, _ in rows)
    if residual is None:
        passed = False
    elif residual > args.max_residual:
        passed = False
    if args.expect_lighthouses and len(rows) != args.expect_lighthouses:
        passed = False
    return passed, rows


def diagnose_divergence(lighthouses, counts):
    """
    Return a reason string if the solve has clearly run away, else None.

    The first global solve commits base station poses and every later solve starts from them,
    so a bad first solve poisons the whole session. Two tells: the optimizer keeps rejecting
    its own fits, or the stations end up implausibly far apart in height.
    """
    if counts['failures'] > 5 and counts['failures'] > 2 * max(counts['solves'], 1):
        return ('%d of %d solves rejected by the optimizer'
                % (counts['failures'], counts['failures'] + counts['solves']))
    heights = [lh.pose[2] for lh in lighthouses.values() if lh.pose and lh.position_set]
    if len(heights) > 1 and max(heights) - min(heights) > 1.5:
        return ('base stations solved %.1f m apart in height'
                % (max(heights) - min(heights)))
    for lighthouse in lighthouses.values():
        sigma = lighthouse.sigma_pos_mm
        if sigma and max(sigma) > 1000.0:
            return 'LH%d uncertainty is %.0f m' % (lighthouse.index, max(sigma) / 1e3)
    return None


def format_table(lighthouses, stability, counts, elapsed, args,
                 reference=None, seen=None, residual=None):
    """Render the live progress table."""
    seen = seen or {}
    lines = []
    lines.append('  elapsed %5.0fs   scenes %-4d solves %-4d acquired %-3d failures %-3d'
                 % (elapsed, counts['scenes'], counts['solves'],
                    counts['acquired'], counts['failures']))
    if residual is not None:
        lines.append('  fit residual %.5f rad  (healthy < %.3f; a diverged run reads ~0.06)'
                     % (residual, args.max_residual))
    diverged = diagnose_divergence(lighthouses, counts)
    if diverged:
        lines.append('')
        lines.append('  *** DIVERGED: %s' % diverged)
        lines.append('  *** This cannot recover. Stop now (ENTER), check that all base')
        lines.append('  *** stations are visible from the start, and run again.')
    lines.append('')
    lines.append('  %-4s %-14s %-3s %-4s %-5s %-23s %-21s %s'
                 % ('', '', '', '', '', 'position uncertainty', 'rotation uncertainty',
                    'moved'))
    lines.append('  %-4s %-14s %-3s %-4s %-5s %7s %7s %7s  %6s %6s %6s  %s'
                 % ('LH', 'serial (TF)', 'ch', 'set', 'seen',
                    'sx[mm]', 'sy[mm]', 'sz[mm]', 'rx', 'ry', 'rz', 'drift[mm]'))
    lines.append('  ' + '-' * 100)
    if not lighthouses:
        lines.append('  (waiting for base stations to be identified...)')
    for index in sorted(lighthouses):
        lighthouse = lighthouses[index]
        sigma = lighthouse.sigma_pos_mm
        sigma_txt = ('%7.1f %7.1f %7.1f' % tuple(sigma)) if sigma else '%7s %7s %7s' % (
            '-', '-', '-')
        rot = lighthouse.sigma_rot_mrad
        rot_txt = ('%6.1f %6.1f %6.1f' % tuple(rot)) if rot else '%6s %6s %6s' % ('-', '-', '-')
        drift = stability.drift_mm(index)
        drift_txt = '%9.1f' % drift if drift is not None else '%9s' % '-'
        gauge = reference is not None and int(lighthouse.id) == reference
        flag = '*' if gauge else (' ' if sigma and max(sigma) <= args.max_sigma_mm else '!')
        seen_txt = '%d' % seen[index] if index in seen else '-'
        lines.append('  %-4d %-14s %-3s %-4s %-5s %s  %s  %s %s'
                     % (index, 'LHB-%X' % int(lighthouse.id), lighthouse.mode,
                        'Y' if lighthouse.position_set else 'n',
                        seen_txt, sigma_txt, rot_txt, drift_txt, flag))
    if reference is not None:
        lines.append('')
        lines.append('  * = reference base station: its pose and yaw are held fixed in every')
        lines.append('    solve, so its drift is 0 and its sigma is not a quality measure.')
    if seen:
        lines.append('  seen = measurements contributed to the last scene (needs --driver-v 100)')
    lines.append('')
    lines.append('  Drive to a new spot, stop for >5 s, repeat. Press ENTER when done.')
    return lines


def run_session(args, working):
    """Run the calibration launch and monitor it until the operator stops it."""
    log_path = os.path.join(os.path.dirname(working), 'calibration_session.log')
    command = [
        'ros2', 'launch', 'libsurvive_ros2', 'libsurvive_ros2.launch.py',
        'calibrate:=true', 'calibration:=%s' % working,
        'verbosity:=%d' % args.driver_verbosity,
        'refine:=%s' % ('true' if args.refine else 'false'),
    ] + args.launch_args

    print('Launching: %s' % ' '.join(command))
    print('Driver log: %s' % log_path)
    print('')

    log_handle = open(log_path, 'w')
    # PYTHONUNBUFFERED keeps `ros2 launch` from block-buffering the node output it re-emits,
    # so the scene/solve counters update promptly. stdin must not be inherited or the child
    # would race this script for the ENTER keypress.
    child_env = dict(os.environ, PYTHONUNBUFFERED='1')
    process = subprocess.Popen(
        command, stdout=log_handle, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
        start_new_session=True, env=child_env)

    watcher = LogWatcher(log_path)
    stability = StabilityTracker(args.stable_window)
    started = time.time()
    interactive = sys.stdin.isatty()
    drawn = 0
    lighthouses = {}

    try:
        while True:
            if process.poll() is not None:
                print('\nDriver exited unexpectedly (code %d). See %s'
                      % (process.returncode, log_path))
                break

            watcher.poll()
            found = read_calibration(working)
            if found:
                lighthouses = found
                stability.update(time.time(), lighthouses)

            lines = format_table(lighthouses, stability, watcher.counts,
                                 time.time() - started, args,
                                 watcher.reference, watcher.seen, watcher.residual)
            if interactive and drawn:
                sys.stdout.write('\033[%dA\033[J' % drawn)
            sys.stdout.write('\n'.join(lines) + '\n')
            sys.stdout.flush()
            drawn = len(lines)

            if interactive:
                ready, _, _ = select.select([sys.stdin], [], [], args.poll_interval)
                if ready:
                    sys.stdin.readline()
                    break
            else:
                time.sleep(args.poll_interval)
                if args.duration and time.time() - started > args.duration:
                    break
    except KeyboardInterrupt:
        print('\nInterrupted.')

    if process.poll() is None:
        print('\nStopping driver...')
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGINT)
            process.wait(timeout=20)
        except (subprocess.TimeoutExpired, ProcessLookupError, PermissionError):
            try:
                os.killpg(os.getpgid(process.pid), signal.SIGKILL)
                process.wait(timeout=5)
            except (subprocess.TimeoutExpired, ProcessLookupError, PermissionError):
                pass
    log_handle.close()

    # Re-read after shutdown: this is the file that gets installed, and the driver's last solve
    # or shutdown save can still have moved a pose. Its poses go into the stability window as the
    # newest sample, so the drift limit is judged against exactly what would be installed.
    final = read_calibration(working)
    if final:
        stability.update(time.time(), final)
    else:
        print('Could not read the final calibration from %s.' % working)
    return (final, stability, parse_coverage(log_path),
            watcher.reference, watcher.residual, watcher.counts)


def parse_coverage(log_path):
    """Read the solver's shutdown coverage summary as {(lighthouse, axis): [bin counts]}."""
    found = {}
    try:
        with open(log_path, 'r', errors='replace') as handle:
            for line in handle:
                match = COVERAGE_RE.search(line)
                if match:
                    counts = [int(v) for v in match.group(3).split()]
                    found[(int(match.group(1)), int(match.group(2)))] = counts
    except OSError:
        pass
    return found


def report_coverage(coverage, desired):
    """
    Show which viewing angles are still unobserved, and hence where to stand next.

    A low fit residual with a high variance means the data is consistent but does not pin the
    geometry down. That is almost always an angular coverage problem: observations bunched in
    front of each base station leave its orientation weakly constrained.
    """
    if not coverage:
        return
    print('')
    print('Angular coverage per base station (target %d observations per bin)' % desired)
    print('  %-14s %s' % ('lighthouse.axis', ' '.join('%9s' % b for b in BIN_LABELS)))
    short = 0
    for key in sorted(coverage):
        counts = coverage[key]
        cells = []
        for value in counts:
            cells.append('%8d%s' % (value, ' ' if value >= desired else '!'))
            if value < desired:
                short += 1
        print('  %-14s %s' % ('%d.%d' % key, ' '.join(cells)))
    total = sum(len(v) for v in coverage.values())
    print('  %d of %d bins below target (marked !)' % (short, total))
    if short:
        edges = sum(1 for counts in coverage.values()
                    for i, v in enumerate(counts) if v < desired and i in (0, len(counts) - 1))
        middle = short - edges
        if edges > middle:
            print('  The gaps are at the sweep EDGES, so the tracker stayed in the middle of')
            print("  each base station's view. Go to the far corners, and stand directly")
            print('  underneath each base station -- that is an extreme angle for it.')
        else:
            print('  Spend longer at more distinct spots; several viewing angles are unvisited.')


def report(args, rows, residual=None):
    """Print the final verdict."""
    print('')
    if residual is None:
        print('  FAIL  no successful solve was ever reported')
    elif residual > args.max_residual:
        print('  FAIL  fit residual %.5f rad > %.5f -- the solve does not explain the data'
              % (residual, args.max_residual))
    else:
        print('  OK    fit residual %.5f rad (healthy)' % residual)
    print('=' * 72)
    for lighthouse, reasons, gauge in rows:
        sigma = lighthouse.sigma_pos_mm
        sigma_txt = 'max %.1f mm' % max(sigma) if sigma else 'unknown'
        if gauge:
            print('  GAUGE LH%d (id %s, ch %s) -- reference; sigma/drift not applicable'
                  % (lighthouse.index, lighthouse.id, lighthouse.mode))
            continue
        if reasons:
            print('  FAIL  LH%d (id %s, ch %s) -- %s'
                  % (lighthouse.index, lighthouse.id, lighthouse.mode, sigma_txt))
            for reason in reasons:
                print('          - %s' % reason)
        else:
            print('  OK    LH%d (id %s, ch %s) -- %s'
                  % (lighthouse.index, lighthouse.id, lighthouse.mode, sigma_txt))

    if args.expect_lighthouses and len(rows) != args.expect_lighthouses:
        print('  FAIL  found %d base stations, expected %d'
              % (len(rows), args.expect_lighthouses))
    print('=' * 72)


def main():
    parser = argparse.ArgumentParser(
        description='Run and check a libsurvive base station calibration.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--calibration', default=DEFAULT_CALIBRATION,
                        help='where a passing calibration is installed')
    parser.add_argument('--working', default=DEFAULT_WORKING,
                        help='scratch file libsurvive writes during the session')
    parser.add_argument('--archive-dir', default=DEFAULT_ARCHIVE,
                        help='where previous calibrations are moved')
    parser.add_argument('--max-sigma-mm', type=float, default=150.0,
                        help='sanity bound on a base station position sigma. This is a '
                             'divergence backstop, not an accuracy target: healthy runs '
                             'measured 25-56 mm, diverged ones 1e8. Fit residual is the '
                             'real quality gate')
    parser.add_argument('--max-residual', type=float, default=0.003,
                        help='reject if the solver fit residual exceeds this [rad]. Healthy '
                             'runs measured 0.00036-0.00089, a diverged run 0.06')
    parser.add_argument('--max-drift-mm', type=float, default=5.0,
                        help='reject if a pose still moves this much within the window')
    parser.add_argument('--stable-window', type=float, default=60.0,
                        help='trailing window, in seconds, used for the drift check')
    parser.add_argument('--refine', action='store_true',
                        help='start from the installed calibration and let the scene solver '
                             'refine it, instead of solving from scratch. Solving from scratch '
                             'depends on the very first solve landing in the right minimum, '
                             'which fails easily with trackers that each see only two stations')
    parser.add_argument('--min-solves', type=int, default=20,
                        help='with --refine, require at least this many global solves before '
                             'accepting, so an unchanged seed cannot pass')
    parser.add_argument('--expect-lighthouses', type=int, default=0,
                        help='require exactly this many base stations (0 = any)')
    parser.add_argument('--poll-interval', type=float, default=2.0,
                        help='seconds between progress updates')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='auto-stop after N seconds when stdin is not a terminal')
    parser.add_argument('--driver-verbosity', type=int, default=10,
                        help='libsurvive log level; 100 adds per-base-station scene '
                             'participation (the "seen" column) but makes large logs')
    parser.add_argument('--desired-coverage', type=int, default=30,
                        help='observations per angular bin libsurvive aims for '
                             '(must match gss-desired-coverage)')
    parser.add_argument('--keep-working', action='store_true',
                        help='do not delete the scratch file afterwards')
    parser.add_argument('--launch-args', nargs='*', default=[],
                        help='extra name:=value arguments passed to the launch file')
    args = parser.parse_args()
    args.calibration = os.path.realpath(os.path.expanduser(args.calibration))
    args.working = os.path.realpath(os.path.expanduser(args.working))
    if args.working == args.calibration:
        parser.error('--working and --calibration must be different files: the scratch file is '
                     'overwritten while solving and deleted afterwards')

    os.makedirs(os.path.dirname(args.working) or '.', exist_ok=True)

    print('libsurvive base station calibration')
    print('')
    # Only the scratch files are moved aside here. The installed calibration stays where it
    # is until a new one has passed, so an aborted or rejected session leaves the robot with
    # the calibration it had, not with none at all.
    # libsurvive's default config.json is cleared too, unless it is the installed calibration.
    scratch = [args.working, os.path.realpath(os.path.join(DEFAULT_DIR, 'config.json'))]
    moved = archive_existing([p for p in scratch if p != args.calibration], args.archive_dir)
    for source, destination in moved:
        print('  archived %s -> %s' % (source, destination))
    if os.path.isfile(args.calibration):
        print('  current calibration %s stays installed until a new one passes'
              % args.calibration)
        # Seed the scratch file with the installed calibration so the base station identities
        # and factory calibration (OOTX) carry over: decoding the OOTX broadcast from scratch
        # takes minutes per station and stalls on any occlusion.
        with open(args.calibration, 'r') as handle:
            seed = handle.read()
        if args.refine:
            print('  REFINE mode: its base station poses are the starting point and get refined')
        else:
            # Mark every pose unsolved so the table and the acceptance check only ever see
            # poses solved in this session, never the seeded ones (--force-calibrate clears
            # them in the driver anyway).
            seed = seed.replace('"PositionSet":"1"', '"PositionSet":"0"')
            print('  base station identities seeded from it; poses are re-solved from scratch')
        with open(args.working, 'w') as handle:
            handle.write(seed)
    elif args.refine:
        print('  --refine needs an installed calibration at %s' % args.calibration)
        return 1
    print('')
    print('  NOTE: there will be NO tracker poses (nothing in RViz) until every base station')
    print('  has been identified and the first global solve has run, typically 1-3 minutes.')
    print('  Watch the counters below (acquired = base stations solved), not RViz.')
    print('')
    print('  Start where ALL base stations are visible and hold still for ~30 s: the')
    print('  first solve fixes the base station poses and everything after builds on it.')
    print('  Then drive across the whole workspace, including the corners.')
    print('  Scenes are only captured while the robot is STANDING STILL for >0.3 s,')
    print('  and at most one every 3 s, so pause for ~5 s at each spot.')
    print('')

    lighthouses, stability, coverage, reference, residual, counts = run_session(
        args, args.working)
    passed, rows = evaluate(lighthouses, stability, args, reference, residual)
    report(args, rows, residual)
    if args.refine and counts['solves'] < args.min_solves:
        print('  only %d global solves (need %d with --refine): the poses may still be the '
              'seed, keep collecting scenes' % (counts['solves'], args.min_solves))
        passed = False
    report_coverage(coverage, args.desired_coverage)

    if not passed:
        print('')
        print('Calibration REJECTED. Nothing was installed; the previous calibration')
        print('at %s is untouched.' % args.calibration)
        print('Run again, pausing longer and covering more of the workspace.')
        print('Scratch file kept at %s' % args.working)
        return 1

    # Pin the reference base station, so the world frame stays anchored to the same station in
    # later sessions. Keep the one the solver held fixed (the gauge): the other poses were solved
    # relative to it. Only if none was reported, take the best determined station. Without this
    # libsurvive picks the lowest BaseStationID (poser.c:236), which is arbitrary.
    gauge = next((r[0] for r in rows if r[2]), None)
    best = gauge or min(rows, key=lambda row: sum(row[0].var_pos or [1e9]))[0]
    with open(args.working, 'r') as handle:
        text = handle.read()
    text = set_global_entry(text, 'reference-basestation', best.id)
    # Copy the previous calibration to the archive and swap the new one in with a rename, so
    # the installed file is never missing, even if this is interrupted.
    for source, destination in archive_existing([args.calibration], args.archive_dir, keep=True):
        print('  archived previous %s -> %s' % (source, destination))
    install_atomically(text, args.calibration)
    if not args.keep_working:
        os.remove(args.working)

    print('')
    print('Calibration ACCEPTED.')
    print('  installed:            %s' % args.calibration)
    print('  reference base station: LHB-%X (pinned so the world frame is reproducible)'
          % int(best.id))
    print('')
    print('It is now used automatically, with base station re-solving disabled:')
    print('  ros2 launch libsurvive_ros2 libsurvive_ros2.launch.py rosbridge:=true')
    return 0


if __name__ == '__main__':
    sys.exit(main())
