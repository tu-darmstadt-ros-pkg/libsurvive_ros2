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
Live RViz guidance for a libsurvive base station calibration.

The scene solver bins every observation by the angle at which a base station saw the tracker,
and a calibration is only well constrained once all of those bins are filled. Those bins live in
angle space, but the operator moves in room space, so this node projects the deficit back onto
the room: it draws where each base station can see, and marks the single best place to put the
tracker next.

Bins are reproduced client side using the same rule as driver_global_scene_solver.c, so no
change to libsurvive or to the driver is needed. The trade is that this node cannot know whether
a base station really saw the tracker (occlusion, sensor facing), so it over counts slightly.
Treat it as guidance; the table libsurvive prints when it shuts down is the authority.

Usage:
    ros2 run libsurvive_ros2 coverage_viz
    rviz2 -d $(ros2 pkg prefix libsurvive_ros2)/share/libsurvive_ros2/rviz/coverage.rviz
"""

import math
import os
import re

from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

# Matches driver_global_scene_solver.c: 5 bins across a 120 degree sweep.
SWEEP_RANGE = 2.0944
NUM_BINS = 5
BIN_LABELS = ('-60..-36', '-36..-12', '-12..+12', '+12..+36', '+36..+60')

# Typical Vive base station rotor tilt, used until the real value is read from the config.
DEFAULT_TILT = (-0.047, 0.047)
DEFAULT_PHASE = (0.0, 0.0)

LH_BLOCK_RE = re.compile(r'"lighthouse(\d+)"\s*:\s*\{(.*?)^\}', re.S | re.M)


def parse_array(block, key):
    """Return a "key":["1","2",...] config entry as floats, or None."""
    match = re.search(r'"%s"\s*:\s*\[([^\]]*)\]' % re.escape(key), block)
    if not match:
        return None
    try:
        return [float(v.strip().strip('"')) for v in match.group(1).split(',') if v.strip()]
    except ValueError:
        return None


def parse_scalar(block, key):
    """Return a "key":"value" config entry, or None."""
    match = re.search(r'"%s"\s*:\s*"([^"]*)"' % re.escape(key), block)
    return match.group(1) if match else None


def read_fcal(path):
    """
    Read per base station rotor tilt and phase, keyed by the TF serial (LHB-XXXX).

    Only the optical constants come from the config; poses are taken from TF so that everything
    is already in the frame the driver publishes.
    """
    out = {}
    try:
        with open(os.path.expanduser(path), 'r') as handle:
            text = handle.read()
    except OSError:
        return out
    for match in LH_BLOCK_RE.finditer(text):
        block = match.group(2)
        ident = parse_scalar(block, 'id')
        if not ident:
            continue
        tilt = parse_array(block, 'fcaltilt') or list(DEFAULT_TILT)
        phase = parse_array(block, 'fcalphase') or list(DEFAULT_PHASE)
        out['LHB-%X' % int(ident)] = (tilt, phase)
    return out


def quat_to_matrix(quat):
    """Rotation matrix from a (w, x, y, z) quaternion."""
    w, x, y, z = quat
    norm = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class BaseStation:
    """A base station's pose and the optical constants needed to reproduce its binning."""

    def __init__(self, name):
        self.name = name
        self.position = None
        self.rotation = None
        self.tilt = list(DEFAULT_TILT)
        self.phase = list(DEFAULT_PHASE)
        self.have_fcal = False

    def update_pose(self, position, quat):
        self.position = position
        self.rotation = quat_to_matrix(quat)

    @property
    def boresight(self):
        """Return the unit vector the base station looks along: its local -Z."""
        return -self.rotation[:, 2]

    def sweep_angles(self, points):
        """
        Angles both rotors would report for world points, shape (N,) each.

        Mirrors survive_reproject_axis_gen2: the caller negates Z, the rotors are tilted by
        +/-30 degrees plus the factory tilt, and pi/2 is removed so that zero is the boresight.
        The small curve/gibbous/ogee terms are omitted; they are milliradian scale and do not
        move a point between 24 degree wide bins.
        """
        local = (np.asarray(points, dtype=float) - self.position) @ self.rotation
        x, y, z = local[:, 0], local[:, 1], -local[:, 2]
        norm_xz = np.hypot(x, z)
        norm_xz[norm_xz < 1e-9] = 1e-9
        base = np.arctan2(z, x)
        out = []
        for axis in (0, 1):
            y_deg = self.tilt[axis] + (1.0 if axis == 0 else -1.0) * math.pi / 6.0
            arg = np.clip(math.tan(y_deg) * y / norm_xz, -1.0, 1.0)
            out.append(base - np.arcsin(arg) - self.phase[axis] - math.pi / 2.0)
        return out

    def bins(self, points, max_range):
        """
        Bin index per axis plus a visibility mask, for world points.

        Visibility is taken as both sweep angles landing inside the solver's own +/-60 degree
        range, which is a truer field of view than the nominal cone because it is the same
        test that decides whether an observation can be binned at all.
        """
        raw = [angle / SWEEP_RANGE * NUM_BINS + NUM_BINS / 2.0
               for angle in self.sweep_angles(points)]
        indices = [np.floor(value).astype(int) for value in raw]
        visible = np.ones(len(points), dtype=bool)
        for value in indices:
            visible &= (value >= 0) & (value < NUM_BINS)
        distance = np.linalg.norm(np.asarray(points, dtype=float) - self.position, axis=1)
        visible &= distance <= max_range
        return [np.clip(value, 0, NUM_BINS - 1) for value in indices], visible


def ramp(fraction):
    """Dark blue to bright yellow ramp for the score heat map."""
    fraction = max(0.0, min(1.0, fraction))
    return (0.15 + 0.85 * fraction, 0.15 + 0.75 * fraction, 0.75 - 0.65 * fraction)


class TrackerState:
    """Motion and capture bookkeeping for one tracker, like the solver keeps per object."""

    def __init__(self, position, now):
        self.position = position
        self.last_tf = now
        self.last_move = now
        self.last_scene = 0.0


class CoverageViz(Node):
    """Publishes RViz markers guiding the operator to the next useful tracker placement."""

    def __init__(self):
        super().__init__('libsurvive_coverage_viz')
        self.declare_parameter('world_frame', 'libsurvive_world')
        self.declare_parameter('config_file',
                               '~/.config/libsurvive/calibration_in_progress.json')
        self.declare_parameter('tf_topic', '/tf')
        self.declare_parameter('tf_static_topic', '/tf_static')
        self.declare_parameter('desired_coverage', 30)
        self.declare_parameter('counts_per_scene', 9)
        self.declare_parameter('heights', [0.0, 0.75, 1.5, 2.2])
        self.declare_parameter('cell', 0.4)
        self.declare_parameter('margin', 1.5)
        self.declare_parameter('max_range', 7.0)
        self.declare_parameter('still_speed', 0.05)
        self.declare_parameter('still_time', 0.3)
        self.declare_parameter('scene_gap', 3.0)
        self.declare_parameter('rate', 2.0)
        # z=0 in the libsurvive world frame is NOT the floor: with the auto floor
        # disabled the origin sits wherever the solve put it. Inferred from the
        # lowest tracker placement seen unless overridden.
        self.declare_parameter('floor_z', float('nan'))

        self.world = self.get_parameter('world_frame').value
        self.desired = int(self.get_parameter('desired_coverage').value)
        self.per_scene = int(self.get_parameter('counts_per_scene').value)
        self.heights = list(self.get_parameter('heights').value)
        self.cell = float(self.get_parameter('cell').value)
        self.margin = float(self.get_parameter('margin').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.still_speed = float(self.get_parameter('still_speed').value)
        self.still_time = float(self.get_parameter('still_time').value)
        self.scene_gap = float(self.get_parameter('scene_gap').value)

        self.stations = {}
        self.coverage = {}
        self.trackers = {}
        self.scenes = []
        self.grid = None
        self.grid_shape = None
        self.floor_z = None

        self.markers = self.create_publisher(MarkerArray, '~/markers', 1)
        self.create_subscription(
            TFMessage, self.get_parameter('tf_topic').value, self.on_tf, 100)
        latched = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            TFMessage, self.get_parameter('tf_static_topic').value, self.on_tf_static, latched)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.publish)
        self.create_timer(10.0, self.print_table)
        self.create_timer(2.0, self.load_fcal)
        self.load_fcal()
        self.get_logger().info(
            'coverage_viz up; waiting for %s children on TF' % self.world)

    # ---- inputs -----------------------------------------------------------------

    def load_fcal(self):
        """Pick up rotor constants once the driver has written its config."""
        table = read_fcal(self.get_parameter('config_file').value)
        for name, (tilt, phase) in table.items():
            station = self.stations.setdefault(name, BaseStation(name))
            if not station.have_fcal:
                station.tilt, station.phase, station.have_fcal = tilt, phase, True

    def on_tf_static(self, msg):
        for transform in msg.transforms:
            if transform.header.frame_id != self.world:
                continue
            name = transform.child_frame_id
            if not name.startswith('LHB-'):
                continue
            station = self.stations.setdefault(name, BaseStation(name))
            trans, rot = transform.transform.translation, transform.transform.rotation
            station.update_pose(np.array([trans.x, trans.y, trans.z]),
                                (rot.w, rot.x, rot.y, rot.z))
            for axis in (0, 1):
                self.coverage.setdefault((name, axis), np.zeros(NUM_BINS, dtype=int))

    def on_tf(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        for transform in msg.transforms:
            if transform.header.frame_id != self.world:
                continue
            name = transform.child_frame_id
            if name.startswith('LHB-'):
                continue
            trans = transform.transform.translation
            position = np.array([trans.x, trans.y, trans.z])
            state = self.trackers.get(name)
            if state is None:
                state = self.trackers[name] = TrackerState(position, now)
            else:
                elapsed = now - state.last_tf
                if elapsed > 1e-6:
                    speed = float(np.linalg.norm(position - state.position)) / elapsed
                    if speed > self.still_speed:
                        state.last_move = now
                state.position, state.last_tf = position, now
            self.floor_z = (position[2] if self.floor_z is None
                            else min(self.floor_z, position[2]))
            self.count_scene(state, now)

    @property
    def tracker(self):
        """Position of the tracker that moved last, i.e. the one the operator is placing."""
        if not self.trackers:
            return None
        return max(self.trackers.values(), key=lambda t: t.last_move).position

    def count_scene(self, state, now):
        """
        Approximate the solver's capture rule for one tracker: still, and spaced in time.

        This is a client-side estimate. The solver also requires the tracker's light data to
        have changed since its last scene, and it does not report which scenes it took.
        """
        if not self.ready():
            return
        if now - state.last_move < self.still_time:
            return
        if now - state.last_scene < self.scene_gap:
            return
        state.last_scene = now
        self.scenes.append(state.position.copy())
        point = state.position.reshape(1, 3)
        for name, station in self.stations.items():
            if station.position is None:
                continue
            indices, visible = station.bins(point, self.max_range)
            if not visible[0]:
                continue
            for axis in (0, 1):
                self.coverage[(name, axis)][indices[axis][0]] += self.per_scene

    def ready(self):
        return any(s.position is not None for s in self.stations.values())

    # ---- scoring ----------------------------------------------------------------

    def floor_reference(self):
        """World z of the floor: overridden, else the lowest tracker placement seen."""
        override = float(self.get_parameter('floor_z').value)
        if not math.isnan(override):
            return override
        if self.floor_z is not None:
            return self.floor_z
        heights = [s.position[2] for s in self.stations.values() if s.position is not None]
        return min(heights) - 2.0 if heights else 0.0

    def build_grid(self):
        """Build a floor grid spanning the base stations, evaluated at each height."""
        points = [s.position for s in self.stations.values() if s.position is not None]
        if not points:
            return False
        arr = np.array(points)
        lo, hi = arr[:, :2].min(axis=0) - self.margin, arr[:, :2].max(axis=0) + self.margin
        xs = np.arange(lo[0], hi[0] + self.cell, self.cell)
        ys = np.arange(lo[1], hi[1] + self.cell, self.cell)
        mesh_x, mesh_y = np.meshgrid(xs, ys, indexing='ij')
        self.grid_shape = (xs, ys)
        self.grid = np.stack([mesh_x.ravel(), mesh_y.ravel()], axis=1)
        return True

    def score(self):
        """
        Deficient bins each candidate placement would fill.

        Returns the per cell best score over the candidate heights, and the height achieving it,
        so a spot reachable only from a ladder is still proposed with the right height.
        """
        if self.grid is None and not self.build_grid():
            return None, None
        cells = len(self.grid)
        floor = self.floor_reference()
        best = np.zeros(cells, dtype=int)
        best_height = np.full(cells, floor)
        deficient = {key: counts < self.desired for key, counts in self.coverage.items()}
        for offset in self.heights:
            height = floor + offset
            points = np.hstack([self.grid, np.full((cells, 1), height)])
            total = np.zeros(cells, dtype=int)
            for name, station in self.stations.items():
                if station.position is None:
                    continue
                indices, visible = station.bins(points, self.max_range)
                for axis in (0, 1):
                    need = deficient.get((name, axis))
                    if need is None:
                        continue
                    total += (visible & need[indices[axis]]).astype(int)
            improved = total > best
            best_height[improved] = height
            best[improved] = total[improved]
        return best, best_height

    # ---- output -----------------------------------------------------------------

    def print_table(self):
        if not self.coverage:
            return
        short = sum(int((c < self.desired).sum()) for c in self.coverage.values())
        total = NUM_BINS * len(self.coverage)
        self.get_logger().info(
            'estimated coverage: %d/%d bins filled, %d scenes counted'
            % (total - short, total, len(self.scenes)))

    def publish(self):
        if not self.ready():
            return
        best, best_height = self.score()
        if best is None:
            return
        heights = [s.position[2] for s in self.stations.values() if s.position is not None]
        if len(heights) > 1 and max(heights) - min(heights) > 1.5:
            self.get_logger().warn(
                'base stations span %.1f m in height; the calibration looks diverged and this '
                'guidance is meaningless until it is redone' % (max(heights) - min(heights)),
                throttle_duration_sec=20.0)
        array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        # Start from a clean slate every cycle, so markers that are no longer published (the
        # target once every bin is full) disappear instead of lingering in RViz.
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)

        def new(ns, mid, kind, scale):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = self.world, stamp
            marker.ns, marker.id, marker.type, marker.action = ns, mid, kind, Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x, marker.scale.y, marker.scale.z = scale
            return marker

        peak = int(best.max()) if len(best) else 0

        heat = new('heatmap', 0, Marker.CUBE_LIST, (self.cell, self.cell, 0.02))
        for (x, y), value, height in zip(self.grid, best, best_height):
            if value <= 0:
                continue
            red, green, blue = ramp(value / peak if peak else 0.0)
            heat.points.append(Point(x=float(x), y=float(y), z=float(height)))
            heat.colors.append(ColorRGBA(r=red, g=green, b=blue,
                                         a=0.25 + 0.55 * (value / peak if peak else 0.0)))
        array.markers.append(heat)

        if peak > 0:
            index = int(np.argmax(best))
            target = np.array([self.grid[index][0], self.grid[index][1], best_height[index]])
            ball = new('target', 0, Marker.SPHERE, (0.45, 0.45, 0.45))
            ball.pose.position = Point(x=float(target[0]), y=float(target[1]),
                                       z=float(target[2]))
            ball.color = ColorRGBA(r=1.0, g=0.15, b=0.15, a=0.9)
            array.markers.append(ball)

            label = new('target', 1, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.32))
            label.pose.position = Point(x=float(target[0]), y=float(target[1]),
                                        z=float(target[2]) + 0.5)
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            label.text = ('PLACE HERE  %.2f m above floor  (fills %d bins)'
                          % (target[2] - self.floor_reference(), peak))
            array.markers.append(label)

            if self.tracker is not None:
                lead = new('target', 2, Marker.LINE_STRIP, (0.04, 0.0, 0.0))
                lead.points = [Point(x=float(self.tracker[0]), y=float(self.tracker[1]),
                                     z=float(self.tracker[2])),
                               Point(x=float(target[0]), y=float(target[1]),
                                     z=float(target[2]))]
                lead.color = ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.8)
                array.markers.append(lead)

        watching = []
        for order, (name, station) in enumerate(sorted(self.stations.items())):
            if station.position is None:
                continue
            # Whether this base station can see the tracker right now. Geometric, so it does
            # not account for occlusion or which way the tracker's sensors face.
            sees = False
            if self.tracker is not None:
                _, visible = station.bins(self.tracker.reshape(1, 3), self.max_range)
                sees = bool(visible[0])
            if sees:
                watching.append(name)
            worst = min((int(self.coverage[(name, a)].min()) for a in (0, 1)), default=0)
            good = worst >= self.desired
            colour = ColorRGBA(r=0.2 if good else 1.0, g=0.9 if good else 0.5,
                               b=0.3 if good else 0.1, a=0.9 if sees else 0.25)

            cone = new('cone/%s' % name, order, Marker.LINE_LIST, (0.015, 0.0, 0.0))
            cone.color = colour
            origin = Point(x=float(station.position[0]), y=float(station.position[1]),
                           z=float(station.position[2]))
            floor = np.hstack([self.grid, np.zeros((len(self.grid), 1))])
            _, visible = station.bins(floor, self.max_range)
            seen = self.grid[visible]
            if len(seen):
                hull = seen[np.argsort(np.arctan2(seen[:, 1] - station.position[1],
                                                  seen[:, 0] - station.position[0]))]
                for pick in hull[::max(1, len(hull) // 24)]:
                    cone.points.append(origin)
                    cone.points.append(Point(x=float(pick[0]), y=float(pick[1]), z=0.0))
            array.markers.append(cone)

            text = new('labels', order, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.22))
            text.pose.position = Point(x=float(station.position[0]),
                                       y=float(station.position[1]),
                                       z=float(station.position[2]) + 0.3)
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            filled = sum(int((self.coverage[(name, a)] >= self.desired).sum()) for a in (0, 1))
            text.text = '%s  %d/10 bins  %s' % (name, filled,
                                                'IN VIEW' if sees else 'no view')
            array.markers.append(text)

        if self.tracker is not None:
            status = new('status', 0, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.26))
            status.pose.position = Point(x=float(self.tracker[0]), y=float(self.tracker[1]),
                                         z=float(self.tracker[2]) + 0.35)
            status.color = ColorRGBA(r=0.6, g=1.0, b=0.6, a=1.0)
            status.text = ('seen by %d/%d: %s' % (len(watching), len(self.stations),
                                                  ', '.join(sorted(n[4:] for n in watching))
                                                  or 'none'))
            array.markers.append(status)

        if self.scenes:
            dots = new('scenes', 0, Marker.SPHERE_LIST, (0.12, 0.12, 0.12))
            dots.color = ColorRGBA(r=0.2, g=0.6, b=1.0, a=0.9)
            dots.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                           for p in self.scenes]
            array.markers.append(dots)

        self.markers.publish(array)

    def summary(self):
        """Print the estimated table so it can be diffed against libsurvive's own."""
        if not self.coverage:
            return
        print('')
        print("Estimated angular coverage (client side; libsurvive's table is the truth)")
        print('  %-18s %s' % ('station.axis', ' '.join('%9s' % b for b in BIN_LABELS)))
        for (name, axis) in sorted(self.coverage):
            counts = self.coverage[(name, axis)]
            cells = ['%8d%s' % (v, ' ' if v >= self.desired else '!') for v in counts]
            print('  %-18s %s' % ('%s.%d' % (name, axis), ' '.join(cells)))
        print('  %d scenes counted' % len(self.scenes))


def main():
    rclpy.init()
    node = CoverageViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
