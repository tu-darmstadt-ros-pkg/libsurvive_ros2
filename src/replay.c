// Copyright 2026 Aljoscha Schmidt
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// Replay a raw libsurvive recording (made with --record) through libsurvive and print every
// reported pose, one per line:
//
//   serial timecode_s runtime_s x y z qw qx qy qz
//
// All arguments are libsurvive flags, e.g.
//   libsurvive_replay --playback session.rec --playback-factor 0
//     -c /abs/path/cal.json --disable-calibrate 1
// Note: libsurvive resolves a relative -c path under ~/.config/libsurvive/, so pass it absolute.
// libsurvive's own log goes to stderr. Used by scripts/calibrate_from_recording.py.
#include <stdio.h>
#include <survive.h>

static void log_fn(SurviveContext *ctx, SurviveLogLevel level, const char *msg)
{
  (void)ctx;
  (void)level;
  fprintf(stderr, "%s\n", msg);
}

static void pose_fn(SurviveObject *so, survive_long_timecode timecode, const SurvivePose *pose)
{
  survive_default_pose_process(so, timecode, pose);
  printf("%s %.6f %.6f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n", so->serial_number,
                   timecode / (double)so->timebase_hz, survive_run_time(so->ctx), pose->Pos[0],
    pose->Pos[1],
                   pose->Pos[2], pose->Rot[0], pose->Rot[1], pose->Rot[2], pose->Rot[3]);
}

int main(int argc, char **argv)
{
  SurviveContext *ctx = survive_init_internal(argc, argv, 0, log_fn);
  if (ctx == 0) {
    return 1;
  }
  survive_install_pose_fn(ctx, pose_fn);
  if (survive_startup(ctx) != 0) {
    fprintf(stderr, "libsurvive startup failed\n");
    return 2;
  }
  while (survive_poll(ctx) == 0) {
  }
  survive_close(ctx);
  return 0;
}
