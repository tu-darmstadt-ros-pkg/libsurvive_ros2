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
Launch libsurvive_ros2 with the trackers' robot frames, in a tf tree of its own.

This is libsurvive_ros2.launch.py plus two things it cannot do on its own:

  * A namespaced tf tree (/<namespace>/tf, /<namespace>/tf_static) rather than the
    default global /tf -- libsurvive_ros2.launch.py supports this via its `tf_remap`
    argument, which this launch file always turns on.
  * Static transforms, read from a YAML file, from each tracker (by serial) to the frame
    it is bolted to, and optionally a parent for the tracking frame.

The result is a measurement tree next to the robot's own /tf, not part of it. Standard tf
listeners only read one topic pair, and a child frame that the robot already publishes
(e.g. base_link below odom) would get a second parent, so give the frames here their own
names (e.g. lighthouse/base_link). Using the trackers for localization needs a fusion
node that publishes into the robot's tree; that is out of scope here.

The transform list has to be able to hold any number of trackers, and ROS 2's
declarative launch formats (XML or YAML) have no construct to loop over a runtime-read
list to generate one node per entry -- only a Python launch file can do that. So the
transforms live in a plain YAML *data* file (config/robot_frames.yaml), and this script
is the small amount of Python needed to turn that data into nodes.

Usage:
    ros2 launch libsurvive_ros2 libsurvive_ros2_frames.launch.py \\
        namespace:=front_tracker frames_config:=/path/to/robot_frames.yaml
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Must match the `tracking_frame` parameter set in libsurvive_ros2.launch.py. Not itself
# a launch argument there (it is hardcoded in that file), so it is repeated here rather
# than threaded through.
TRACKING_FRAME = 'libsurvive_world'

DEFAULT_FRAMES_CONFIG = os.path.join(
    get_package_share_directory('libsurvive_ros2'), 'config', 'robot_frames.yaml'
)

# Passed straight through to libsurvive_ros2.launch.py.
PASSTHROUGH_ARGS = ('calibrate', 'refine', 'calibration', 'verbosity', 'filter_profile',
                    'driver_extra_args', 'composable', 'rosbridge', 'foxbridge',
                    'velocity_topic', 'record')


def quat_from_rpy(roll, pitch, yaw):
    """
    Convert roll/pitch/yaw (radians) to an (x, y, z, w) quaternion.

    Same convention tf2's own static_transform_publisher uses for --roll/--pitch/--yaw
    (equivalent to tf2::Quaternion::setRPY), so a transform round-trips identically
    whether or not it happens to pass through invert() below.
    """
    half_r, half_p, half_y = roll / 2.0, pitch / 2.0, yaw / 2.0
    cr, sr = math.cos(half_r), math.sin(half_r)
    cp, sp = math.cos(half_p), math.sin(half_p)
    cy, sy = math.cos(half_y), math.sin(half_y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_normalize(quat):
    norm = math.sqrt(sum(c * c for c in quat)) or 1.0
    return tuple(c / norm for c in quat)


def quat_rotate(quat, vec):
    """Rotate a 3-vector by a unit quaternion (x, y, z, w)."""
    qx, qy, qz, qw = quat
    vx, vy, vz = vec
    cx, cy, cz = (qy * vz - qz * vy, qz * vx - qx * vz, qx * vy - qy * vx)
    cx, cy, cz = (cx + qw * vx, cy + qw * vy, cz + qw * vz)
    dx, dy, dz = (qy * cz - qz * cy, qz * cx - qx * cz, qx * cy - qy * cx)
    return (vx + 2.0 * dx, vy + 2.0 * dy, vz + 2.0 * dz)


def invert_pose(xyz, quat):
    """Invert a (translation, quaternion) transform: parent<->child."""
    quat = quat_normalize(quat)
    inv_quat = (-quat[0], -quat[1], -quat[2], quat[3])
    inv_xyz = tuple(-c for c in quat_rotate(inv_quat, xyz))
    return inv_xyz, inv_quat


def transform_to_args(entry, parent_frame, child_frame):
    """
    Turn one YAML transform entry into static_transform_publisher CLI arguments.

    `entry` gives the transform as parent_frame -> child_frame, via `xyz` plus either
    `rpy` or `quaternion`, unless `invert: true`, in which case it is given the other
    way round (child_frame -> parent_frame) and is inverted here before publishing --
    see the direction warning at the top of config/robot_frames.yaml.
    """
    xyz = tuple(float(v) for v in entry.get('xyz', (0.0, 0.0, 0.0)))
    if 'quaternion' in entry:
        quat = tuple(float(v) for v in entry['quaternion'])
    else:
        roll, pitch, yaw = (float(v) for v in entry.get('rpy', (0.0, 0.0, 0.0)))
        quat = quat_from_rpy(roll, pitch, yaw)

    if entry.get('invert', False):
        xyz, quat = invert_pose(xyz, quat)

    args = ['--frame-id', parent_frame, '--child-frame-id', child_frame,
            '--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2])]
    # Always emit as a quaternion: an inverted rpy has no clean roll/pitch/yaw in
    # general (the axes no longer separate), whereas the quaternion is exact either way.
    args += ['--qx', str(quat[0]), '--qy', str(quat[1]), '--qz', str(quat[2]),
             '--qw', str(quat[3])]
    return args


def load_frame_nodes(config_path, namespace):
    """Read `config_path` and build one static_transform_publisher Node per transform."""
    with open(os.path.expanduser(config_path), 'r') as handle:
        config = yaml.safe_load(handle) or {}

    configured_frame = config.get('tracking_frame', TRACKING_FRAME)
    if configured_frame != TRACKING_FRAME:
        print(f'[libsurvive_ros2_frames] WARNING: {config_path} sets tracking_frame: '
              f"'{configured_frame}', but the driver always uses '{TRACKING_FRAME}'. "
              'Fix the config or these transforms will attach to the wrong frame.')

    nodes = []
    world_transform = config.get('world_transform')
    if world_transform:
        child = world_transform.get('child_frame', TRACKING_FRAME)
        if child != TRACKING_FRAME:
            print(f'[libsurvive_ros2_frames] WARNING: world_transform.child_frame is '
                  f"'{child}', not '{TRACKING_FRAME}' -- this will not attach to the "
                  'tracking frame the driver actually publishes.')
        args = transform_to_args(world_transform, world_transform['parent_frame'], child)
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='libsurvive_world_transform', namespace=namespace,
            remappings=[('/tf_static', 'tf_static')], arguments=args, output='log'))

    for tracker in config.get('trackers') or []:
        args = transform_to_args(tracker, tracker['serial'], tracker['frame'])
        # Node names may only be alphanumeric/underscore -- tracker serials (e.g.
        # "LHR-804A1B3A") have hyphens, so those are swapped for underscores here. This
        # is only the name shown in `ros2 node list`; --frame-id above keeps the real
        # serial, which is what has to match the frame libsurvive actually publishes.
        safe_serial = tracker['serial'].replace('-', '_')
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'libsurvive_frame_{safe_serial}', namespace=namespace,
            remappings=[('/tf_static', 'tf_static')], arguments=args, output='log'))

    if not world_transform and not config.get('trackers'):
        print(f'[libsurvive_ros2_frames] {config_path} defines no transforms -- the '
              'driver will still run, publishing under its own namespaced tf tree, '
              'just not attached to anything else yet.')

    return nodes


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration('namespace').perform(context)
    frames_config = LaunchConfiguration('frames_config').perform(context)

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(os.path.dirname(__file__), 'libsurvive_ros2.launch.py')),
        launch_arguments=(
            [('namespace', namespace), ('tf_remap', 'true')]
            + [(name, LaunchConfiguration(name)) for name in PASSTHROUGH_ARGS]
        ))

    return [driver] + load_frame_nodes(frames_config, namespace)


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('namespace', default_value='libsurvive',
                              description='Namespace for every topic this launch file '
                                          'creates, tf and tf_static included.'),
        DeclareLaunchArgument('frames_config', default_value=DEFAULT_FRAMES_CONFIG,
                              description='YAML file describing the static transforms '
                                          'from each tracker to a robot frame, and '
                                          'optionally a parent for the tracking frame. '
                                          'See config/robot_frames.yaml.'),
        # Forwarded as-is to libsurvive_ros2.launch.py; see that file for details.
        DeclareLaunchArgument('calibrate', default_value='false'),
        DeclareLaunchArgument('refine', default_value='false'),
        DeclareLaunchArgument('calibration', default_value=os.path.join(
            os.path.expanduser('~'), '.config', 'libsurvive', 'lighthouse_calibration.json')),
        DeclareLaunchArgument('verbosity', default_value='10'),
        DeclareLaunchArgument('filter_profile', default_value='default'),
        DeclareLaunchArgument('driver_extra_args', default_value=''),
        DeclareLaunchArgument('composable', default_value='false'),
        DeclareLaunchArgument('rosbridge', default_value='false'),
        DeclareLaunchArgument('foxbridge', default_value='false'),
        DeclareLaunchArgument('velocity_topic', default_value='velocity'),
        DeclareLaunchArgument('record', default_value='false'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=launch_setup)])
