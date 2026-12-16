# Copyright 2022 Andrew Symington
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

import os
import re
import shutil
import tempfile

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

# Bag to save data
LOG_DIR = launch.logging.launch_config.log_dir

# The locked, known-good lighthouse calibration produced by the calibrate_lighthouses script.
# Base station poses define the libsurvive_world frame, so this file is what keeps that frame
# stable across runs.
DEFAULT_CALIBRATION = os.path.join(
    os.path.expanduser('~'), '.config', 'libsurvive', 'lighthouse_calibration.json'
)

# Opt-in filter tuning, selected with filter_profile:=<name> and applied on top of libsurvive's
# defaults whenever the driver runs against a locked calibration (never while calibrating).
# 'high_vibration' was tuned for one tracked robot (vibration from tracks and a fan) by
# replaying its recordings offline; it is not a general improvement -- see the README section
# "Filter tuning" before using it on other hardware.
FILTER_PROFILES = {
    'default': '',
    'high_vibration': ('--time-window 3226400 '
                       '--move-threshold-acc 0.12 --move-threshold-gyro 0.2 '
                       '--imu-acc-variance 3e-3'),
}


def instance_tag(context):
    """Name this driver instance by its namespace, for files that must not be shared."""
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    return re.sub(r'[^A-Za-z0-9_]', '_', namespace) or 'root'


def build_driver_args(context):
    """
    Assemble the libsurvive command line.

    In the default (locked) mode the calibration is copied to a throwaway runtime file and
    libsurvive is pointed at the copy. libsurvive rewrites its config file on startup and
    whenever a base station pose changes, so running directly against the golden file would
    let a bad session overwrite a good calibration.
    """
    # `~` after `:=` is not expanded by the shell, and libsurvive resolves a relative -c path
    # under ~/.config/libsurvive/, so always hand it an absolute path.
    calibration = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('calibration').perform(context)))
    calibrate = LaunchConfiguration('calibrate').perform(context).lower() in ('true', '1')
    profile = LaunchConfiguration('filter_profile').perform(context)
    if profile not in FILTER_PROFILES:
        raise ValueError(f"filter_profile '{profile}' unknown; choose one of "
                         f'{", ".join(sorted(FILTER_PROFILES))}')
    extra = ' '.join(f for f in (FILTER_PROFILES[profile],
                                 LaunchConfiguration('driver_extra_args').perform(context).strip())
                     if f)

    if calibrate:
        # Solve the base station poses and write them straight to `calibration`. Disabling the
        # auto floor keeps the world Z origin defined by the solve instead of by the lowest
        # observed tracker. --force-calibrate discards any stored poses and solves from scratch;
        # with refine:=true the stored poses are kept as the starting point and the global scene
        # solver only refines them, which avoids the fragile first solve.
        os.makedirs(os.path.dirname(calibration) or '.', exist_ok=True)
        verbosity = LaunchConfiguration('verbosity').perform(context)
        refine = LaunchConfiguration('refine').perform(context).lower() in ('true', '1')
        force = '' if refine else '--force-calibrate 1 '
        return f'{force}--gss-auto-floor-height 0 -v {verbosity} -c {calibration}'

    if not os.path.isfile(calibration):
        print(
            f'[libsurvive_ros2] WARNING: no lighthouse calibration at {calibration}.\n'
            '[libsurvive_ros2] Falling back to libsurvive defaults, which leaves the global '
            'scene solver enabled -- the libsurvive_world frame WILL move while you drive.\n'
            "[libsurvive_ros2] Run 'ros2 run libsurvive_ros2 calibrate_lighthouses' to fix this."
        )
        return extra

    # One runtime file per driver instance: several drivers in one launch share the log
    # directory, and each must run against its own calibration.
    os.makedirs(LOG_DIR, exist_ok=True)
    handle, runtime = tempfile.mkstemp(
        prefix=f'libsurvive_runtime_{instance_tag(context)}_', suffix='.json', dir=LOG_DIR)
    os.close(handle)
    shutil.copyfile(calibration, runtime)
    # --disable-calibrate stops the global scene solver from re-solving base station poses at
    # runtime. Poses already marked PositionSet are then frozen for the whole session.
    return f'--disable-calibrate 1 -c {runtime} {extra}'.strip()


def launch_setup(context, *args, **kwargs):
    """Build the driver node(s) once the launch arguments can be resolved."""
    parameters = [
        {'driver_args': build_driver_args(context)},
        {'tracking_frame': 'libsurvive_world'},
        {'imu_topic': 'imu'},
        {'velocity_topic': LaunchConfiguration('velocity_topic')},
        {'joy_topic': 'joy'},
        {'cfg_topic': 'cfg'},
        {'lighthouse_rate': 4.0}]

    # tf2_ros::TransformBroadcaster and StaticTransformBroadcaster both publish to the
    # hardcoded absolute topics "/tf" and "/tf_static" (see transform_broadcaster.hpp),
    # ignoring the node's namespace entirely. Every other topic here is a plain relative
    # name and so already moves under `namespace` -- tf silently does not. Remapping is
    # opt-in (default off) so that anything already watching /tf and /tf_static directly
    # keeps working; turn it on when you actually want a namespaced tf tree, e.g. to run
    # more than one of these drivers, or via libsurvive_ros2_frames.launch.py, which
    # always turns it on because it builds exactly that kind of namespaced tree.
    tf_remap = LaunchConfiguration('tf_remap').perform(context).lower() in ('true', '1')
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')] if tf_remap else []

    # Non-composable launch (regular node)
    libsurvive_node = Node(
        package='libsurvive_ros2',
        executable='libsurvive_ros2_node',
        name='libsurvive_ros2_node',
        namespace=LaunchConfiguration('namespace'),
        condition=UnlessCondition(LaunchConfiguration('composable')),
        output='screen',
        parameters=parameters,
        remappings=remappings)

    # Composable launch (zero-copy node example)
    libsurvive_composable_node = ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container',
        name='libsurvive_ros2_container',
        namespace=LaunchConfiguration('namespace'),
        condition=IfCondition(LaunchConfiguration('composable')),
        composable_node_descriptions=[
            ComposableNode(
                package='libsurvive_ros2',
                plugin='libsurvive_ros2::Component',
                name='libsurvive_ros2_component',
                # The container's namespace does not carry over to the components it loads.
                namespace=LaunchConfiguration('namespace'),
                parameters=parameters,
                remappings=remappings,
                extra_arguments=[
                    {'use_intra_process_comms': True}
                ]
            )
        ],
        output='log')

    # The bag recorder below has to know the real (possibly namespaced) tf topic names,
    # so it is built here rather than as a fixed top-level action.
    namespace = LaunchConfiguration('namespace').perform(context)
    prefix = f'/{namespace}' if tf_remap and namespace else ''
    bag_file = os.path.join(LOG_DIR, f'libsurvive_{instance_tag(context)}.bag')
    bag_record_node = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', bag_file, f'{prefix}/tf', f'{prefix}/tf_static'],
        condition=IfCondition(LaunchConfiguration('record')),
        output='log')

    return [libsurvive_node, libsurvive_composable_node, bag_record_node]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('calibrate', default_value='false',
                              description='Solve base station poses instead of using the '
                                          'locked calibration. Use the calibrate_lighthouses '
                                          'script rather than setting this by hand.'),
        DeclareLaunchArgument('calibration', default_value=DEFAULT_CALIBRATION,
                              description='Path to the locked lighthouse calibration file'),
        DeclareLaunchArgument('refine', default_value='false',
                              description='With calibrate:=true, keep the stored base station '
                                          'poses as the starting point and only refine them '
                                          'instead of solving from scratch'),
        DeclareLaunchArgument('verbosity', default_value='10',
                              description='libsurvive log level while calibrating; 100 also '
                                          'logs per-base-station scene participation'),
        DeclareLaunchArgument('filter_profile', default_value='default',
                              description='Filter tuning applied when running against a '
                                          "locked calibration: 'default' (libsurvive's own "
                                          "settings) or 'high_vibration' (see the README section "
                                          '"Filter tuning").'),
        DeclareLaunchArgument('driver_extra_args', default_value='',
                              description='Extra libsurvive flags appended when running '
                                          'against a locked calibration (ignored while '
                                          'calibrating), after the filter profile.'),
        DeclareLaunchArgument('namespace', default_value='libsurvive',
                              description='Namespace for the non-TF topics'),
        DeclareLaunchArgument('tf_remap', default_value='false',
                              description='Also move /tf and /tf_static under `namespace` '
                                          '(they otherwise stay global regardless of it). '
                                          'Off by default so existing /tf consumers keep '
                                          'working; libsurvive_ros2_frames.launch.py always '
                                          'turns this on.'),
        DeclareLaunchArgument('composable', default_value='false',
                              description='Launch in a composable container'),
        DeclareLaunchArgument('rosbridge', default_value='false',
                              description='Launch a rosbridge'),
        DeclareLaunchArgument('foxbridge', default_value='false',
                              description='Launch a foxglove bridge'),
        DeclareLaunchArgument('velocity_topic', default_value='velocity',
                              description='Topic name for per-device velocity stream'),
        DeclareLaunchArgument('record', default_value='false',
                              description='Record data with rosbag')]

    # For ros webdocker bridge
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_server_node',
        condition=IfCondition(LaunchConfiguration('rosbridge')),
        parameters=[
            {'port': 9090},
        ],
        output='log')
    rosapi_node = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi_node',
        condition=IfCondition(LaunchConfiguration('rosbridge')),
        output='log')

    # For foxglove websocket bridge.
    foxbridge_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        condition=IfCondition(LaunchConfiguration('foxbridge')),
        parameters=[
            {'port': 8765},
        ],
        output='log')

    return LaunchDescription(
        arguments + [
            OpaqueFunction(function=launch_setup),
            foxbridge_node,
            rosbridge_node,
            rosapi_node,
        ])
