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
Measure libsurvive tracking accuracy using rigidly co-mounted trackers.

Trackers bolted to the same rigid body form a constellation whose shape is constant by
construction. Fitting that known shape to each measurement and looking at the residual gives a
per-tracker error signal that needs no external ground truth.

Two trackers detect an error but cannot say which one is wrong. Three localise it: a bad
tracker shifts both baselines it participates in while the opposite baseline is unaffected.
Four or more give a direct per-tracker error, because each can be predicted from the others.
Mount the rigid set on the chassis, not across a compliant joint: an arm that flexes while
driving shows up as tracking error that isn't there.

Both modes are blind to common-mode error. A rigid-body fit residual is invariant to any global
transform, so a world frame that shifts or rotates as a whole cancels out exactly. Use a known
physical reference to catch that.

Usage:
    ros2 run libsurvive_ros2 measure_accuracy --bag <bag> --rigid LHR-AAAA LHR-BBBB LHR-CCCC
    ros2 run libsurvive_ros2 measure_accuracy --duration 120 --rigid LHR-AAAA LHR-BBBB
"""

import argparse
from collections import defaultdict
import math
import sys
import warnings

import numpy as np

TF_TOPIC_DEFAULT = '/tf'
TF_STATIC_TOPIC_DEFAULT = '/tf_static'


def collect_from_bag(path, tf_topic, tf_static_topic, world_frame):
    """Read transforms whose parent is world_frame out of a rosbag2 recording."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    wanted = {tf_topic, tf_static_topic}
    available = {t.name for t in reader.get_all_topics_and_types()}
    missing = wanted - available
    if missing:
        print('  note: topic(s) not in bag: %s' % ', '.join(sorted(missing)))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(wanted & available)))

    dynamic, static = defaultdict(list), defaultdict(list)
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, TFMessage)
        sink = static if topic == tf_static_topic else dynamic
        for tf in msg.transforms:
            if tf.header.frame_id != world_frame:
                continue
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            t, r = tf.transform.translation, tf.transform.rotation
            sink[tf.child_frame_id].append(
                (stamp, np.array([t.x, t.y, t.z]), np.array([r.w, r.x, r.y, r.z])))
    return dynamic, static


def collect_live(duration, tf_topic, tf_static_topic, world_frame):
    """Subscribe and collect transforms whose parent is world_frame for `duration` seconds."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    dynamic, static = defaultdict(list), defaultdict(list)

    def handler(sink):
        def cb(msg):
            for tf in msg.transforms:
                if tf.header.frame_id != world_frame:
                    continue
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                t, r = tf.transform.translation, tf.transform.rotation
                sink[tf.child_frame_id].append(
                    (stamp, np.array([t.x, t.y, t.z]), np.array([r.w, r.x, r.y, r.z])))
        return cb

    rclpy.init()
    node = rclpy.create_node('libsurvive_measure_accuracy')
    node.create_subscription(TFMessage, tf_topic, handler(dynamic), 100)
    latched = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(TFMessage, tf_static_topic, handler(static), latched)
    print('  recording for %.0f s ...' % duration)
    end = node.get_clock().now().nanoseconds * 1e-9 + duration
    try:
        while rclpy.ok() and node.get_clock().now().nanoseconds * 1e-9 < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('  interrupted, analysing what was captured')
    node.destroy_node()
    rclpy.shutdown()
    return dynamic, static


def interpolate(series, times, max_gap):
    """
    Sample a (t, pos, quat) series at `times` by linear interpolation of position.

    Interpolating rather than nearest-neighbour matching matters while driving: at 0.5 m/s a
    20 ms timestamp mismatch is 10 mm of real motion that would otherwise look like error.
    Returns an array of positions with NaN wherever the surrounding samples are too far apart.
    """
    ts = np.array([s[0] for s in series])
    ps = np.array([s[1] for s in series])
    out = np.full((len(times), 3), np.nan)
    idx = np.searchsorted(ts, times)
    for k, (time, i) in enumerate(zip(times, idx)):
        if i == 0 or i >= len(ts):
            continue
        t0, t1 = ts[i - 1], ts[i]
        if t1 - t0 > max_gap:
            continue
        alpha = 0.0 if t1 == t0 else (time - t0) / (t1 - t0)
        out[k] = ps[i - 1] * (1.0 - alpha) + ps[i] * alpha
    return out


def interpolate_quat(series, times, max_gap):
    """
    Sample a (t, pos, quat) series at `times` by slerp, returning (N, 4) xyzw rows.

    Rows where the surrounding samples are too far apart are NaN, matching interpolate().
    """
    from scipy.spatial.transform import Rotation, Slerp
    ts = np.array([s[0] for s in series])
    # stored as (w, x, y, z); scipy wants (x, y, z, w)
    qs = np.array([[s[2][1], s[2][2], s[2][3], s[2][0]] for s in series])
    out = np.full((len(times), 4), np.nan)
    idx = np.searchsorted(ts, times)
    for k, (time, i) in enumerate(zip(times, idx)):
        if i == 0 or i >= len(ts):
            continue
        t0, t1 = ts[i - 1], ts[i]
        if t1 - t0 > max_gap:
            continue
        if t1 == t0:
            out[k] = qs[i]
            continue
        slerp = Slerp([t0, t1], Rotation.from_quat(qs[i - 1:i + 1]))
        out[k] = slerp(time).as_quat()
    return out


def report_motion_split(dynamic, rigid, times, windows, args):
    """
    Compare tracking error while stationary against while moving.

    A rigidly co-mounted pair cannot change its separation or its relative orientation, so any
    variation in either is tracking error. Crucially this holds *while the robot moves*: real
    chassis motion, flipper lift and driving all cancel out of a relative measurement, which
    position-in-world plots cannot separate. Orientation is reported because a pose can be
    badly rotated while its origin still looks about right.
    """
    from scipy.spatial.transform import Rotation
    if len(rigid) < 2:
        print('Static vs moving comparison needs at least 2 rigid trackers\n')
        return

    quats = {f: interpolate_quat(dynamic[f], times, args.max_gap) for f in rigid}
    pos = {f: interpolate(dynamic[f], times, args.max_gap) for f in rigid}

    static_mask = np.zeros(len(times), dtype=bool)
    for a, b in windows:
        static_mask[a:b + 1] = True

    print('Tracking error while stationary vs while moving')
    print('  (a rigid pair cannot change shape or relative orientation; whatever varies is')
    print('   error. Real robot motion cancels out, so this stays valid while driving.)')
    print('  %-30s %-8s %8s %12s %14s'
          % ('pair', 'state', 'samples', 'baseline[mm]', 'rel-orient[mrad]'))
    for i in range(len(rigid)):
        for j in range(i + 1, len(rigid)):
            fa, fb = rigid[i], rigid[j]
            good = ~np.isnan(quats[fa]).any(1) & ~np.isnan(quats[fb]).any(1) \
                & ~np.isnan(pos[fa]).any(1) & ~np.isnan(pos[fb]).any(1)
            for label, sel in (('static', good & static_mask), ('moving', good & ~static_mask)):
                n = int(sel.sum())
                if n < 10:
                    print('  %-30s %-8s %8d %12s %14s'
                          % ('%s<->%s' % (fa[-4:], fb[-4:]), label, n, 'n/a', 'n/a'))
                    continue
                dist = np.linalg.norm(pos[fa][sel] - pos[fb][sel], axis=1)
                rel = Rotation.from_quat(quats[fa][sel]).inv() * Rotation.from_quat(quats[fb][sel])
                dev = np.linalg.norm((rel * rel.mean().inv()).as_rotvec(), axis=1)
                print('  %-30s %-8s %8d %12.1f %14.1f'
                      % ('%s<->%s' % (fa[-4:], fb[-4:]), label, n,
                         (dist - dist.mean()).std() * 1e3, dev.std() * 1e3))
    print('')


def kabsch(source, target):
    """Rigid transform mapping `source` points onto `target` points, least squares."""
    sc, tc = source.mean(axis=0), target.mean(axis=0)
    hmat = (source - sc).T @ (target - tc)
    umat, _, vth = np.linalg.svd(hmat)
    dsign = np.sign(np.linalg.det(vth.T @ umat.T))
    rot = vth.T @ np.diag([1.0, 1.0, dsign]) @ umat.T
    return rot, tc - rot @ sc


def find_static_windows(stacked, times, move_speed, min_duration):
    """
    Return (start, end) index pairs where the rigid set is essentially still.

    Speed is measured on the set centroid across a ~0.5 s baseline rather than between
    consecutive samples. Differencing neighbours amplifies jitter by sqrt(2) and would swamp
    the threshold; over half a second, real motion accumulates and noise does not. A sample
    where any tracker of the set is missing counts as moving, so every window holds the full
    constellation.
    """
    n = len(times)
    if n < 3:
        return []
    centroid = np.mean(stacked, axis=0)
    dt = float(np.median(np.diff(times)))
    span = max(1, int(round(0.5 / dt))) if dt > 0 else 1

    moving = np.ones(n, dtype=bool)
    for i in range(span, n):
        delta = centroid[i] - centroid[i - span]
        elapsed = times[i] - times[i - span]
        if np.isnan(delta).any() or elapsed <= 0:
            continue
        moving[i] = (np.linalg.norm(delta) / elapsed) > move_speed

    windows, start = [], None
    for i in range(n):
        if not moving[i] and start is None:
            start = i
        elif moving[i] and start is not None:
            if times[i - 1] - times[start] >= min_duration:
                windows.append((start, i - 1))
            start = None
    if start is not None and times[n - 1] - times[start] >= min_duration:
        windows.append((start, n - 1))
    return windows


def report_discovery(dynamic, static):
    print('Frames published under the world frame')
    print('  %-22s %8s %9s %9s' % ('frame', 'samples', 'rate [Hz]', 'span [s]'))
    for name in sorted(dynamic):
        series = dynamic[name]
        span = series[-1][0] - series[0][0] if len(series) > 1 else 0.0
        rate = (len(series) - 1) / span if span > 0 else 0.0
        print('  %-22s %8d %9.1f %9.1f' % (name, len(series), rate, span))
    if static:
        print('  static (base stations): %s' % ', '.join(sorted(static)))
    print('')


def report_jitter(dynamic, rigid, stacked, times, windows, args):
    """Per-axis standing jitter, which is precision uncontaminated by motion."""
    print('Static jitter (robot stationary) -- this is precision, per tracker')
    if not windows:
        print('  no static window >= %.0f s found; park the robot and re-record\n'
              % args.min_static)
        return
    print('  %-22s %7s %8s %8s %8s %9s' % ('frame', 'dur[s]', 'sx[mm]', 'sy[mm]', 'sz[mm]',
                                           'centre'))
    for start, end in windows[:args.max_windows]:
        centre = np.nanmean(stacked[:, start:end + 1, :].reshape(-1, 3), axis=0)
        for k, name in enumerate(rigid):
            block = stacked[k, start:end + 1, :]
            block = block[~np.isnan(block).any(axis=1)]
            if len(block) < 5:
                continue
            sd = block.std(axis=0) * 1e3
            print('  %-22s %7.1f %8.2f %8.2f %8.2f   (%+.1f,%+.1f)'
                  % (name, times[end] - times[start], sd[0], sd[1], sd[2],
                     centre[0], centre[1]))
        print('')


def report_rigid(rigid, stacked, times, windows, args):
    """
    Fit the known constellation to every sample and attribute the error per tracker.

    A plain rigid-fit residual detects a fault but smears it across every tracker, so it is
    reported only as a summary. Attribution uses pairwise baseline deviations (with three
    trackers, the culprit is the one common to both deviating pairs) or, with four or more,
    a leave-one-out fit that predicts each tracker from the others.
    """
    print('Rigid-constellation error (needs no ground truth)')
    if not windows:
        print('  cannot calibrate the constellation without a static window\n')
        return None, None

    count = len(rigid)
    pairs = [(a, b) for a in range(count) for b in range(a + 1, count)]
    means = [np.nanmean(stacked[:, w[0]:w[1] + 1, :], axis=1) for w in windows]
    per_window = np.array([[np.linalg.norm(mu[a] - mu[b]) for a, b in pairs] for mu in means])

    # The constellation is rigid, so these distances must agree between parking spots.
    # Any spread here is position-dependent tracking error, measured without ground truth.
    print('  constellation measured at each static window [mm]:')
    print('  %8s %14s %s' % ('t+[s]', 'centre',
                             ' '.join('%11s' % ('%s-%s' % (rigid[a][-4:], rigid[b][-4:]))
                                      for a, b in pairs)))
    for w, mu, dist in zip(windows, means, per_window):
        print('  %8.0f  (%+5.1f,%+5.1f) %s'
              % (times[w[0]] - times[0], np.nanmean(mu[:, 0]), np.nanmean(mu[:, 1]),
                 ' '.join('%11.1f' % (d * 1e3) for d in dist)))
    if len(windows) > 1:
        spread = per_window.max(axis=0) - per_window.min(axis=0)
        print('  %24s %s' % ('spread across spots:',
                             ' '.join('%11.1f' % (v * 1e3) for v in spread)))
        print('  -> a rigid constellation cannot change shape; this spread is tracking error')

    jitter = [float(np.nanmean(np.nanstd(stacked[:, w[0]:w[1] + 1, :], axis=1)))
              for w in windows]
    median = np.median(per_window, axis=0)
    typical = int(np.argmin(np.abs(per_window - median).sum(axis=1)))
    best = windows[typical]
    ref = means[typical]
    print('')
    print('  reference constellation: window at t+%.0f s (closest to the per-pair median'
          % (times[best[0]] - times[0]))
    print('  across all %d windows; its own jitter is %.2f mm)'
          % (len(windows), jitter[typical] * 1e3))

    valid = np.flatnonzero(~np.isnan(stacked).any(axis=(0, 2)))
    deviation = np.full((len(pairs), len(times)), np.nan)
    shape_error = np.full(len(times), np.nan)
    attributed = np.full((count, len(times)), np.nan)
    centroid = np.full((len(times), 3), np.nan)

    for i in valid:
        measured = stacked[:, i, :]
        centroid[i] = measured.mean(axis=0)
        for k, (a, b) in enumerate(pairs):
            deviation[k, i] = abs(np.linalg.norm(measured[a] - measured[b])
                                  - np.linalg.norm(ref[a] - ref[b]))
        rot, trans = kabsch(ref, measured)
        shape_error[i] = float(np.linalg.norm(measured - (ref @ rot.T + trans), axis=1).mean())
        if count >= 4:
            # Predict each tracker from the others; a faulty tracker cannot hide in the fit.
            for k in range(count):
                others = [j for j in range(count) if j != k]
                rot, trans = kabsch(ref[others], measured[others])
                attributed[k, i] = float(np.linalg.norm(measured[k] - (rot @ ref[k] + trans)))
        else:
            for k in range(count):
                mine = [j for j, (a, b) in enumerate(pairs) if k in (a, b)]
                attributed[k, i] = float(np.mean(deviation[mine, i]))

    print('')
    print('  pairwise baseline deviation from the calibrated constellation:')
    print('  %-45s %9s %9s %9s' % ('pair', 'rms[mm]', 'p95[mm]', 'max[mm]'))
    for k, (a, b) in enumerate(pairs):
        row = deviation[k][~np.isnan(deviation[k])]
        if len(row) == 0:
            continue
        print('  %-45s %9.2f %9.2f %9.2f'
              % ('%s <-> %s' % (rigid[a], rigid[b]),
                 math.sqrt(float((row ** 2).mean())) * 1e3,
                 float(np.percentile(row, 95)) * 1e3, float(row.max()) * 1e3))

    summary = shape_error[~np.isnan(shape_error)]
    if len(summary):
        print('')
        print('  whole-constellation shape error: rms %.2f mm, max %.2f mm'
              % (math.sqrt(float((summary ** 2).mean())) * 1e3, float(summary.max()) * 1e3))

    print('')
    label = ('leave-one-out error (each tracker predicted from the others)' if count >= 4
             else 'attribution score (mean deviation of the pairs a tracker appears in)')
    print('  per-tracker %s:' % label)
    print('  %-22s %10s %10s %10s' % ('frame', 'rms[mm]', 'p95[mm]', 'max[mm]'))
    for k, name in enumerate(rigid):
        row = attributed[k][~np.isnan(attributed[k])]
        if len(row) == 0:
            continue
        print('  %-22s %10.2f %10.2f %10.2f'
              % (name, math.sqrt(float((row ** 2).mean())) * 1e3,
                 float(np.percentile(row, 95)) * 1e3, float(row.max()) * 1e3))
    if count == 3:
        print('  (with 3 trackers the culprit is the one scoring high while the third stays low;')
        print('   a 4th chassis tracker turns this into a direct per-tracker error)')
    print('')
    return attributed, centroid


def report_spots(rigid, stacked, times, windows):
    """
    With one tracker, list each parked position and how far apart they were.

    No ground truth is available from a single tracker, but if you park it on two physically
    marked points a measured distance apart, comparing that distance against the tape measure
    is a genuine absolute accuracy check.
    """
    if len(windows) < 1:
        return
    print('Parked positions (park on marked points to compare against a tape measure)')
    print('  %-6s %-9s %s' % ('spot', 'dur[s]', 'position x / y / z [m]'))
    spots = []
    for index, (start, end) in enumerate(windows):
        mean = np.nanmean(stacked[0, start:end + 1, :], axis=0)
        if np.isnan(mean).any():
            continue
        spots.append(mean)
        print('  %-6d %-9.1f %+7.3f %+7.3f %+7.3f'
              % (len(spots), times[end] - times[start], mean[0], mean[1], mean[2]))
    if len(spots) > 1:
        print('')
        print('  measured distances between parked positions [m]:')
        for a in range(len(spots)):
            for b in range(a + 1, len(spots)):
                print('    spot %d <-> spot %d : %.4f'
                      % (a + 1, b + 1, float(np.linalg.norm(spots[a] - spots[b]))))
    print('')


def report_map(residual, centroid, cell):
    """Bin the error by floor position; this is where coverage gaps show up."""
    if residual is None:
        return
    err = np.nanmax(residual, axis=0)
    ok = ~np.isnan(err) & ~np.isnan(centroid).any(axis=1)
    if ok.sum() < 20:
        print('Error map: not enough samples\n')
        return
    err, pos = err[ok], centroid[ok]
    gx = np.floor(pos[:, 0] / cell).astype(int)
    gy = np.floor(pos[:, 1] / cell).astype(int)
    cells = defaultdict(list)
    for x, y, e in zip(gx, gy, err):
        cells[(x, y)].append(e)

    print('Error map, %.1f m cells -- RMS of the worst tracker [mm]' % cell)
    print('  (blank = never visited; high values mean poor base station coverage)')
    xs = range(min(gx), max(gx) + 1)
    ys = range(max(gy), min(gy) - 1, -1)
    header = '        ' + ''.join('%6.1f' % (x * cell) for x in xs)
    print(header)
    for y in ys:
        row = '  %5.1f ' % (y * cell)
        for x in xs:
            vals = cells.get((x, y))
            row += '%6s' % ('' if not vals
                            else '%.1f' % (math.sqrt(float(np.mean(np.square(vals)))) * 1e3))
        print(row)
    print('')


def report_jumps(dynamic, args):
    """
    Flag samples that depart from a constant velocity prediction, i.e. discontinuities.

    Thresholding implied speed cannot work here: a 60 mm step in one 50 ms frame is 1.2 m/s,
    which is ordinary driving. Predicting each sample from the previous two and looking at the
    residual isolates the discontinuity from the motion, at any speed.

    The threshold adapts to each tracker's own noise, so a noisy tracker reports its real
    outliers instead of thousands of false positives. Note that a one-sample spike is counted
    at roughly twice its size, because the position jumps out and back again.
    """
    print('Jump detection (constant-velocity residual; threshold is per tracker)')
    print('  %-22s %7s %10s %10s %10s' % ('frame', 'jumps', 'median[mm]', 'thresh[mm]',
                                          'largest[mm]'))
    found = []
    for name in sorted(dynamic):
        series = sorted(dynamic[name], key=lambda s: s[0])
        stamps, residuals = [], []
        for (t0, p0, _), (t1, p1, _), (t2, p2, _) in zip(series, series[1:], series[2:]):
            first, second = t1 - t0, t2 - t1
            if first <= 1e-6 or second <= 1e-6:
                continue
            if first > args.max_gap or second > args.max_gap:
                continue
            predicted = p1 + (p1 - p0) / first * second
            residuals.append(float(np.linalg.norm(p2 - predicted)))
            stamps.append(t2)
        if not residuals:
            print('  %-22s %7s' % (name, 'n/a'))
            continue
        residuals = np.array(residuals)
        typical = float(np.median(residuals))
        threshold = max(args.jump_thresh, args.jump_sigma * typical)
        hits = np.flatnonzero(residuals > threshold)
        for i in hits:
            found.append((stamps[i], name, residuals[i] * 1e3))
        print('  %-22s %7d %10.1f %10.1f %10.1f'
              % (name, len(hits), typical * 1e3, threshold * 1e3,
                 float(residuals.max()) * 1e3))
    print('')
    return found


def report_static_changes(static, jumps):
    """Correlate tracker jumps with base station poses moving at runtime."""
    print('Base station pose changes on the static topic')
    events = []
    for name in sorted(static):
        series = sorted(static[name], key=lambda s: s[0])
        moved = 0.0
        for (_, p0, _), (t1, p1, _) in zip(series, series[1:]):
            step = float(np.linalg.norm(p1 - p0))
            if step > 1e-5:
                events.append((t1, name, step * 1e3))
                moved = max(moved, step)
        print('  %-22s %5d changes, largest %.2f mm'
              % (name, sum(1 for e in events if e[1] == name), moved * 1e3))
    if not static:
        print('  none recorded (record /tf_static too -- it carries the base stations)')
    elif events and jumps:
        near = sum(1 for jt, _, _ in jumps
                   if any(abs(jt - et) < 1.0 for et, _, _ in events))
        print('  %d of %d tracker jumps fall within 1 s of a base station change'
              % (near, len(jumps)))
        if near:
            print('  -> the world frame is moving under you; lock the calibration')
    print('')


def main():
    warnings.filterwarnings('ignore', category=RuntimeWarning)
    parser = argparse.ArgumentParser(
        description='Measure libsurvive tracking accuracy from rigidly co-mounted trackers.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--bag', help='rosbag2 directory to analyse')
    source.add_argument('--duration', type=float, help='record live for this many seconds')
    parser.add_argument('--rigid', nargs='*', default=[],
                        help='frames of trackers bolted to the same rigid body '
                             '(3+ attributes error to one tracker, 2 only detects it)')
    parser.add_argument('--world-frame', default='libsurvive_world')
    parser.add_argument('--tf-topic', default=TF_TOPIC_DEFAULT)
    parser.add_argument('--tf-static-topic', default=TF_STATIC_TOPIC_DEFAULT)
    parser.add_argument('--move-speed', type=float, default=0.02,
                        help='centroid speed below this counts as standing still [m/s]')
    parser.add_argument('--min-static', type=float, default=2.0,
                        help='shortest usable static window [s]')
    parser.add_argument('--max-windows', type=int, default=8,
                        help='how many static windows to print')
    parser.add_argument('--max-gap', type=float, default=0.2,
                        help='ignore sample pairs further apart than this [s]')
    parser.add_argument('--jump-thresh', type=float, default=0.02,
                        help='floor on the jump threshold [m]')
    parser.add_argument('--jump-sigma', type=float, default=6.0,
                        help='jump threshold as a multiple of a tracker median residual')
    parser.add_argument('--cell', type=float, default=1.0, help='error map cell size [m]')
    args = parser.parse_args()

    if not args.bag and not args.duration:
        parser.error('give either --bag <path> or --duration <seconds>')

    if args.bag:
        dynamic, static = collect_from_bag(
            args.bag, args.tf_topic, args.tf_static_topic, args.world_frame)
    else:
        dynamic, static = collect_live(
            args.duration, args.tf_topic, args.tf_static_topic, args.world_frame)

    if not dynamic:
        print('No transforms with parent frame %r were found.' % args.world_frame)
        print('Check --world-frame and --tf-topic (a namespaced stack uses e.g. /my_robot/tf).')
        return 1

    print('')
    report_discovery(dynamic, static)

    for name in args.rigid:
        if name not in dynamic:
            print('  warning: --rigid frame %r never appeared; ignoring' % name)
    rigid = [f for f in args.rigid if f in dynamic]
    if args.rigid and not rigid:
        print('None of the --rigid frames appeared; tracked frames are: %s'
              % ', '.join(sorted(dynamic)))
        return 1
    rigid = rigid or sorted(dynamic)
    if not args.rigid:
        print('  no --rigid given; assuming all %d tracked frames are on one rigid body.'
              % len(rigid))
        print('  If one of them is on the arm this is wrong -- arm flex will be reported')
        print('  as tracking error. Pass --rigid with only the chassis-mounted trackers.\n')
    single = len(rigid) < 2
    if single:
        print('  only one tracker: reporting jitter, jumps and base station changes.')
        print('  The rigid-constellation check needs a second chassis-mounted tracker.\n')
    if len(rigid) == 2:
        print('  note: with 2 rigid trackers only the baseline length is checked, so an')
        print('  error is detected but not attributed. A third chassis tracker fixes that.\n')

    for name in rigid:
        dynamic[name].sort(key=lambda s: s[0])
    base = rigid[int(np.argmax([len(dynamic[f]) for f in rigid]))]
    times = np.array([s[0] for s in dynamic[base]])
    stacked = np.stack([interpolate(dynamic[f], times, args.max_gap) for f in rigid])

    windows = find_static_windows(stacked, times, args.move_speed, args.min_static)
    report_jitter(dynamic, rigid, stacked, times, windows, args)
    report_motion_split(dynamic, rigid, times, windows, args)
    if not single:
        residual, centroid = report_rigid(rigid, stacked, times, windows, args)
        report_map(residual, centroid, args.cell)
    else:
        report_spots(rigid, stacked, times, windows)
    jumps = report_jumps(dynamic, args)
    report_static_changes(static, jumps)
    return 0


if __name__ == '__main__':
    sys.exit(main())
