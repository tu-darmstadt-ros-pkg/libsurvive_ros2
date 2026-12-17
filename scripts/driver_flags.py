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
Filter tuning flags that may be stored with a recording and replayed later.

A recording's manifest keeps the libsurvive flags it was recorded with, and the replay tools pass
them on so the replay filters like the live driver did. Some libsurvive options name files that
libsurvive opens for writing (-c, --log, --record, ...), so manifest flags are never trusted as a
whole. Only filter tuning options are kept, and only with numeric values, so no kept flag can
ever name a file. record_session uses the same check to refuse such flags up front.
"""

import re

# Tracking filter tuning in the pinned libsurvive: the Kalman tracker (survive_kalman_tracker.c),
# the motion detector (survive_sensor_activations.c) and the poser's sensor time window.
ALLOWED_OPTIONS = {'time-window', 'min-report-time', 'use-raw-obs'}
ALLOWED_PREFIXES = (
    'kalman-', 'imu-', 'obs-', 'process-weight-', 'light-', 'move-threshold-',
    'report-ignore-',
)


def is_filter_option(name):
    """Return True for a libsurvive option name (without dashes) that only tunes the filter."""
    if not re.fullmatch(r'[a-z0-9-]+', name):
        return False
    bare = name[3:] if name.startswith('no-') else name
    return bare in ALLOWED_OPTIONS or bare.startswith(ALLOWED_PREFIXES)


def replay_safe_flags(flags):
    """
    Split libsurvive flags into (kept, dropped).

    Tokens are grouped the way libsurvive parses them: an option takes the next token as its
    value unless that is the last token or another option (a token starting with '-' that is
    not a number). A group is kept only for a long filter option whose value, if any, is a
    number; everything else, short options included, is dropped.
    """
    tokens = flags.split()
    kept, dropped, i = [], [], 0
    while i < len(tokens):
        token = tokens[i]
        if not token.startswith('-') or len(token) < 2:
            dropped.append(token)
            i += 1
            continue
        nxt = tokens[i + 1] if i + 1 < len(tokens) else None
        has_value = nxt is not None and not (nxt.startswith('-') and not is_number(nxt))
        group = tokens[i:i + 2] if has_value else [token]
        safe = (token.startswith('--') and is_filter_option(token[2:])
                and (not has_value or is_number(nxt)))
        (kept if safe else dropped).extend(group)
        i += len(group)
    return ' '.join(kept), ' '.join(dropped)


def is_number(token):
    """Return True if libsurvive would read the token as a number."""
    try:
        float(token)
        return True
    except ValueError:
        return False
