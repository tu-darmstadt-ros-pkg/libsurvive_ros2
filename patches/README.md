# Patches applied to the pinned libsurvive

Applied by the `PATCH_COMMAND` of the `libsurvive` external project in `CMakeLists.txt`.

- `keep-locked-lighthouse-on-ootx.patch` -- libsurvive re-decodes every base station's OOTX
  packet a few minutes into a run and compares it with the stored calibration. The station's
  accelerometer reading jitters by a count between packets, which the code counts as "up
  direction changed" and answers by clearing the station's locked pose, after which the poser
  re-solves it from whatever single tracker happens to see it (observed: 13 cm in height, and
  every pose after that point off by tens of millimetres). `--disable-calibrate` only stops the
  global scene solver, not this path. The patch keeps the pose when the station id is unchanged
  and the calibration is locked, and logs "OOTX refreshed ... keeping its pose" instead.
