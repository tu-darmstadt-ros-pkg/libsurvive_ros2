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
Calibrate the base stations offline from a recorded session, and score the result.

Input is a session folder written by record_session.py (session.rec, manifest.yaml, driver.log,
lighthouse_calibration.json). The raw recording is replayed through libsurvive in calibration
mode: station identities are taken from the existing calibration, poses are solved from scratch
by the global scene solver. Only the recording's calibration phases (names starting with
"calib", see record_session.py --profile calib) feed the solver; if the recording has none, the
whole recording does.

The candidate and the currently installed calibration are then both replayed in locked mode over
the full recording and scored on the distance between two trackers that share a rigid body (the
chassis pair): that distance must be constant, so its spread across still moments is calibration
error, and it is measured on the validation phases the solver never saw. Nothing is installed
unless --install is given.

Usage:
    ros2 run libsurvive_ros2 calibrate_from_recording ~/bags/libsurvive_<stamp> \
        --pair <SERIAL_A> <SERIAL_B>
    ros2 run libsurvive_ros2 calibrate_from_recording ~/bags/libsurvive_<stamp> \
        --pair <SERIAL_A> <SERIAL_B> --install
"""

import argparse
from collections import defaultdict
import datetime
import os
import re
import shutil
import subprocess
import sys

import numpy as np
import yaml

DEFAULT_CALIBRATION = os.path.expanduser('~/.config/libsurvive/lighthouse_calibration.json')
DEFAULT_ARCHIVE = os.path.expanduser('~/.config/libsurvive/archive')
# Phases where the robot stands still and the pair distance is a valid measurement.
STATIC_PHASES = ('idle', 'idle_fan_off', 'idle_fan_on', 'hold', 'occlusion', 'lap', 'return_home',
                 'flippers_free', 'flippers_ground')
CALIBRATION_FLAGS = ('--force-calibrate 1 --gss-auto-floor-height 0 --gss-threaded 0 '
                     '--move-threshold-acc 0.12 --move-threshold-gyro 0.2')


def find_replay(explicit):
    if explicit:
        return explicit
    try:
        from ament_index_python.packages import get_package_prefix
        path = os.path.join(get_package_prefix('libsurvive_ros2'), 'lib', 'libsurvive_ros2',
                            'libsurvive_replay')
        if os.path.isfile(path):
            return path
    except Exception:  # noqa: BLE001
        pass
    return shutil.which('libsurvive_replay')


def session_driver_args(manifest):
    """Return the filter flags the session was recorded with, so scoring matches that run."""
    kept, dropped = replay_safe_flags(manifest.get('driver_args') or '')
    if dropped:
        print(f'ignoring manifest driver_args that a replay must not take: {dropped}')
    return kept


def recording_t0(session):
    """Epoch seconds of recording time 0, from the driver's first log line."""
    for line in open(os.path.join(session, 'driver.log'), errors='replace'):
        m = re.search(r'\[(\d+\.\d+)\].*Start listening for events', line)
        if m:
            return float(m.group(1)) - 0.005  # measured offset on two sessions: 5 ms
    raise SystemExit('driver.log has no "Start listening for events" line; cannot align phases')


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


def run_replay(replay, rec, config, flags, out_poses, log_path):
    cmd = [replay, '--playback', rec, '--playback-factor', '0',
           '-c', os.path.abspath(config)] + flags.split()
    with open(out_poses, 'w') as out, open(log_path, 'w') as log:
        subprocess.run(cmd, stdout=out, stderr=log, check=True)


def load_poses(path):
    rows = defaultdict(list)
    for line in open(path):
        p = line.split()
        if len(p) == 10 and p[0].startswith('LHR-'):
            rows[p[0]].append([float(p[2])] + [float(v) for v in p[3:6]])
    return {s: np.array(r) for s, r in rows.items()}


def pair_dist(a, b):
    ta, tb = a[:, 0], b[:, 0]
    pb = np.stack([np.interp(ta, tb, b[:, 1 + i]) for i in range(3)], axis=1)
    idx = np.clip(np.searchsorted(tb, ta), 1, len(tb) - 1)
    near = np.minimum(np.abs(tb[idx] - ta), np.abs(tb[idx - 1] - ta)) < 0.02
    return ta[near], np.linalg.norm(a[near, 1:4] - pb[near], axis=1), a[near, 1:4]


def still_windows(poses, pair, phases):
    """1 s windows inside static phases where the first pair tracker moved < 3 mm."""
    t, d, pos = pair_dist(poses[pair[0]], poses[pair[1]])
    out = []
    for name, s, e in phases:
        w = s
        while w + 1 <= e:
            m = (t >= w) & (t < w + 1)
            if m.sum() >= 5 and np.linalg.norm(pos[m].max(axis=0) - pos[m].min(axis=0)) < 0.003:
                out.append((name, w))
            w += 1
    return out


def score(poses, pair, windows):
    t, d, _ = pair_dist(poses[pair[0]], poses[pair[1]])
    vals = []
    for _, w in windows:
        m = (t >= w) & (t < w + 1)
        vals.append(d[m].mean() * 1000 if m.sum() >= 5 else np.nan)
    v = np.array(vals)
    ok = ~np.isnan(v)
    if ok.sum() < 3:
        return None
    dev = v[ok] - np.median(v[ok])
    return {'n': int(ok.sum()), 'missing': int((~ok).sum()), 'median': float(np.median(v[ok])),
            'spread': float(np.percentile(dev, 95) - np.percentile(dev, 5)),
            'rms': float(np.sqrt(np.mean(dev ** 2))), 'max': float(np.max(np.abs(dev)))}


def station_summary(path):
    text = open(path).read()
    rows = []
    for blk in re.split(r'"lighthouse\d+":\{', text)[1:]:
        lid = re.search(r'"id":"(\d+)"', blk)
        mode = re.search(r'"mode":"(\d+)"', blk)
        pose = re.search(r'"pose":\[([^\]]*)\]', blk)
        var = re.search(r'"variance":\[([^\]]*)\]', blk)
        pset = re.search(r'"PositionSet":"(\d)"', blk)
        if not (lid and pose):
            continue
        p = np.array([float(v) for v in pose.group(1).replace('"', '').split(',')][:3])
        sig = None
        if var:
            variance = [float(v) for v in var.group(1).replace('"', '').split(',')][:3]
            sig = np.sqrt(np.array(variance) * 1e6)
        rows.append({'id': int(lid.group(1)), 'ch': mode.group(1) if mode else '?', 'pos': p,
                     'sigma_mm': sig, 'set': pset.group(1) == '1' if pset else False})
    return rows


def fmt(s):
    if s is None:
        return '   (not enough still windows)'
    untracked = f' (+{s["missing"]} untracked)' if s['missing'] else ''
    return (f'median {s["median"]:6.1f} mm | spread p95-p5 {s["spread"]:6.1f} | '
            f'rms {s["rms"]:5.1f} | max {s["max"]:5.1f} | windows {s["n"]}' + untracked)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument('session', help='session folder from record_session.py')
    ap.add_argument('--pair', nargs=2, required=True,
                    metavar=('SERIAL', 'SERIAL'),
                    help='two trackers on one rigid body (the chassis pair) used for scoring')
    ap.add_argument('--calibration', default=None,
                    help='calibration providing the station identities (OOTX); default: the '
                         'copy in the session folder, else the installed one')
    ap.add_argument('--baseline', default=DEFAULT_CALIBRATION,
                    help='calibration to compare against (scored on the same recording)')
    ap.add_argument('--all-phases', action='store_true',
                    help='feed the whole recording to the solver even if it has calib phases')
    ap.add_argument('--install', action='store_true',
                    help='install the candidate as the locked calibration (previous one archived)')
    ap.add_argument('--driver-args', default=None,
                    help='filter flags for the locked replays (default: the ones the session '
                         'was recorded with, from its manifest)')
    ap.add_argument('--replay', default=None, help='path to the libsurvive_replay binary')
    ap.add_argument('--work', default=None, help='work folder (default: <session>/calibration)')
    args = ap.parse_args()

    session = os.path.abspath(args.session)
    rec = os.path.join(session, 'session.rec')
    manifest = yaml.safe_load(open(os.path.join(session, 'manifest.yaml')))
    identity = args.calibration or os.path.join(session, 'lighthouse_calibration.json')
    if not os.path.isfile(identity):
        identity = DEFAULT_CALIBRATION
    for path in (rec, identity):
        if not os.path.isfile(path):
            raise SystemExit(f'missing {path}')
    replay = find_replay(args.replay)
    if not replay:
        raise SystemExit('libsurvive_replay not found; build the package or pass --replay')
    work = args.work or os.path.join(session, 'calibration')
    os.makedirs(work, exist_ok=True)

    t0 = recording_t0(session)
    phases = [(p['name'], p['start'] - t0, p['end'] - t0) for p in manifest['phases']]
    calib = [(n, s, e) for n, s, e in phases if n.startswith('calib')]
    if calib and not args.all_phases:
        c_start, c_end = min(s for _, s, _ in calib), max(e for _, _, e in calib)
        # The solver gets a little margin on both sides; r_start..r_end is what it really sees.
        r_start, r_end = c_start - 3, c_end + 1
        window_flags = f' --playback-start-time {r_start:.1f} --playback-time {r_end:.1f}'
        print(f'solver input: {len(calib)} calibration phases, '
              f'recording time {c_start:.0f} to {c_end:.0f} s')
    else:
        c_start, c_end = -1e9, 1e9
        r_start, r_end = c_start, c_end
        window_flags = ''
        print('solver input: the whole recording (no calibration phases in the manifest)'
              if not calib
              else 'solver input: the whole recording (--all-phases)')
    # validation = still windows in static phases entirely outside the time range replayed into
    # the solver; without calibration phases everything is in-sample and gets scored as such
    if calib and not args.all_phases:
        validation_phases = [(n, s, e) for n, s, e in phases
                             if n in STATIC_PHASES and not n.startswith('calib')
                             and (e <= r_start or s >= r_end)]
        calib_phases = [(n, s, e) for n, s, e in phases if s >= c_start and e <= c_end and
                        (n.startswith('calib') or n == 'hold')]
    else:
        validation_phases = []
        calib_phases = [(n, s, e) for n, s, e in phases if n in STATIC_PHASES]

    # 1. calibration-mode replay
    seed = os.path.join(work, 'candidate.json')
    text = open(identity).read().replace('"PositionSet":"1"', '"PositionSet":"0"')
    open(seed, 'w').write(text)
    print(f'calibrating from {rec} ...', flush=True)
    run_replay(replay, rec, seed, CALIBRATION_FLAGS + window_flags + ' -v 10',
               os.path.join(work, 'poses_calibration_mode.txt'),
               os.path.join(work, 'calibration.log'))
    log = open(os.path.join(work, 'calibration.log'), errors='replace').read()
    stations = station_summary(seed)
    solves = log.count('Global solve with')
    statuses = defaultdict(int)
    for st in re.findall(r'MP_[A-Z_]+', log):
        statuses[st] += 1
    print(f'  {solves} global solves, {log.count("Adding scene")} scenes, optimizer statuses '
          + ', '.join(f'{k} {v}' for k, v in sorted(statuses.items())))
    for r in stations:
        sig = ' '.join(f'{v:4.0f}' for v in r['sigma_mm']) if r['sigma_mm'] is not None else '?'
        solved = 'yes' if r['set'] else 'NO '
        print(f'  ch{r["ch"]} {r["id"]:08x}: solved {solved}  sigma [mm] {sig}')
    if not stations or len(stations) < len(station_summary(identity)):
        raise SystemExit(f'the solver wrote {len(stations)} station(s), expected '
                         f'{len(station_summary(identity))}; see {work}/calibration.log')
    if not all(r['set'] for r in stations):
        raise SystemExit('not every station was solved; the recording has no usable scenes for it')
    cov = re.findall(r'Coverage (\d+\.\d+)\s+((?:\s*\d+)+)', log)
    if cov:
        print('  angular coverage per station.axis '
              '(5 bins over +/-60 deg; edge bins matter most):')
        for key, counts in cov:
            print(f'    {key}  {counts.strip()}')

    # 2. locked replays of candidate and baseline
    if args.driver_args is not None:
        extra, dropped = replay_safe_flags(args.driver_args)
        if dropped:
            raise SystemExit(f'--driver-args must only hold filter flags; remove: {dropped}')
    else:
        extra = session_driver_args(manifest)
    flags = ('--disable-calibrate 1 ' + extra).strip()
    print(f'locked replays with: {flags}')
    runs = {'candidate': seed}
    if os.path.isfile(args.baseline):
        runs['baseline'] = args.baseline
    poses = {}
    for name, path in runs.items():
        lock = os.path.join(work, f'lock_{name}.json')
        shutil.copyfile(path, lock)
        print(f'scoring {name} ...', flush=True)
        out = os.path.join(work, f'poses_{name}.txt')
        run_replay(replay, rec, lock, flags, out, os.path.join(work, f'lock_{name}.log'))
        poses[name] = load_poses(out)
        missing = [s for s in args.pair if s not in poses[name]]
        if missing:
            raise SystemExit(f'{name}: no poses for {missing}; check --pair')

    # 3. score on identical still windows (stillness is physical, taken from the baseline if
    # present)
    ref = poses.get('baseline', poses['candidate'])
    val_windows = still_windows(ref, args.pair, validation_phases)
    cal_windows = still_windows(ref, args.pair, calib_phases)
    print(f'\nchassis pair {args.pair[0]} - {args.pair[1]}: distance across still windows')
    if validation_phases:
        print(f'  validation ({len(val_windows)} windows the solver never saw):')
        for name in runs:
            print(f'    {name:9s} {fmt(score(poses[name], args.pair, val_windows))}')
    else:
        print('  no validation phases: the whole recording fed the solver, '
              'so every window is in-sample')
    if cal_windows:
        kind = 'calibration stops' if validation_phases else 'all still windows'
        print(f'  {kind} ({len(cal_windows)} windows, in-sample for the candidate):')
        for name in runs:
            print(f'    {name:9s} {fmt(score(poses[name], args.pair, cal_windows))}')
    if 'baseline' in runs:
        base = station_summary(args.baseline)
        moves = []
        for r in stations:
            b = next((x for x in base if x['id'] == r['id']), None)
            if b is not None:
                moves.append(np.linalg.norm(r['pos'] - b['pos']))
        if moves:
            print(f'  station poses moved {min(moves) * 1000:.0f} to '
                  f'{max(moves) * 1000:.0f} mm vs baseline: '
                  'the world frame changes if installed')
    print(f'\ncandidate: {seed}')

    # 4. install
    if args.install:
        os.makedirs(DEFAULT_ARCHIVE, exist_ok=True)
        if os.path.isfile(DEFAULT_CALIBRATION):
            stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
            dest = os.path.join(DEFAULT_ARCHIVE, f'lighthouse_calibration.json.{stamp}')
            shutil.move(DEFAULT_CALIBRATION, dest)
            print(f'archived previous calibration -> {dest}')
        shutil.copyfile(seed, DEFAULT_CALIBRATION)
        print(f'installed {DEFAULT_CALIBRATION}. Anything anchored to libsurvive_world (e.g. a '
              'world_transform in robot_frames.yaml) must be redone.')
    else:
        print('not installed (pass --install)')


if __name__ == '__main__':
    sys.exit(main())
