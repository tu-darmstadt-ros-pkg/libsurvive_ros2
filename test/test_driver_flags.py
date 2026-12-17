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

"""Replay and recording must never pass on a libsurvive option that names a file."""

from driver_flags import replay_safe_flags
import pytest

HIGH_VIBRATION = ('--time-window 3226400 --move-threshold-acc 0.12 --move-threshold-gyro 0.2 '
                  '--imu-acc-variance 3e-3')


def test_filter_profile_is_kept_whole():
    assert replay_safe_flags(HIGH_VIBRATION) == (HIGH_VIBRATION, '')


def test_empty_flags():
    assert replay_safe_flags('') == ('', '')


@pytest.mark.parametrize('unsafe', [
    '-c /home/user/.config/libsurvive/lighthouse_calibration.json',
    '--configfile calibration.json',
    '--init-configfile calibration.json',
    '--log /session/driver.log',
    '--record /session/session.rec',
    '--usbmon-record capture.pcap',
    '--playback other.rec',
    '--playback-factor 1',
    '--force-calibrate 1',
    '--disable-calibrate 0',
    '-p PoserMPFIT',
])
def test_file_and_mode_options_are_dropped(unsafe):
    kept, dropped = replay_safe_flags(f'--time-window 5 {unsafe} --kalman-noise-model 1')
    assert kept == '--time-window 5 --kalman-noise-model 1'
    assert dropped == unsafe


def test_filter_option_with_a_path_is_dropped():
    assert replay_safe_flags('--kalman-foo /etc/passwd') == ('', '--kalman-foo /etc/passwd')


def test_negative_numbers_are_values_not_options():
    assert replay_safe_flags('--obs-pos-variance -1e-3') == ('--obs-pos-variance -1e-3', '')


def test_bare_and_negated_flags():
    assert replay_safe_flags('--use-raw-obs --no-kalman-zvu-moving') == (
        '--use-raw-obs --no-kalman-zvu-moving', '')


def test_stray_tokens_are_dropped():
    assert replay_safe_flags('stray --time-window 5') == ('--time-window 5', 'stray')


@pytest.mark.parametrize('malformed', ['--imu-acc-variance=1', '--kalman-x/../../log'])
def test_malformed_option_names_are_dropped(malformed):
    assert replay_safe_flags(malformed) == ('', malformed)
