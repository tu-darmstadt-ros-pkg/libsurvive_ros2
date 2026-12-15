# Measurements on one robot

These are the measurements behind the `high_vibration` filter profile and the advice in the README.
They come from one tracked robot (September 2026) and are not general results: four
base stations in a 6 x 7 m room, two trackers on the chassis and one on the gripper of a 6-axis
arm, with a fan on the gripper, flipper motors and tracks as vibration sources. Scores are the
distance between the two chassis trackers, which is physically constant.

## Filter tuning (`filter_profile:=high_vibration`)

Found by replaying one raw recording offline through libsurvive with different flags. Against
libsurvive's defaults on the same recording:

- driving error dropped from 244 mm to 36 mm rms,
- error during flipper motion from 71 mm to 2 mm,
- chassis tracker jitter while the arm moved from about 1 mm to under 0.05 mm,

with no added latency and no dropped poses. The cost: very slow, smooth arm motion (below
roughly 1 m/s² and 0.2 rad/s) was sometimes taken for standing still, which showed up as rare
40 mm excursions instead of the 15 mm seen with the defaults.

## Base station calibration

- Calibration from a recording (12 stops, gripper tracker raised at each): 4.5 mm spread
  (p95-p5), 1.4 mm rms, 3.7 mm max on a 16-stop validation lap the solver never saw. The
  previous live calibration scored 24 mm spread on the same lap, and a solve from an ordinary
  drive without raised-tracker stops 22 to 24 mm. The stops where one tracker sees all four
  stations made the difference.
- `--refine`: every refinement tried, live and offline, came out worse than the calibration it
  started from.
- The OOTX unlock that `patches/keep-locked-lighthouse-on-ootx.patch` closes moved one station by
  13 cm in height a few minutes into a run.

## Tracker orientation

Two rigidly mounted chassis trackers disagreed in orientation by 1 to 4 degrees from one parking
spot to the next while their positions agreed to 2 mm. Mount calibration therefore fits
positions only; a full-pose hand-eye solve turned this into 20 to 40 mm of error at the arm's
reach. Mount rotations scatter by about 1 degree (median) between pauses.
