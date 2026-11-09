# Notes

## System
- Moving belt → one fixed camera upstream (camera zone) → tracker (memory) → UR5e with own gripper picks in the pick zone → four bins.
- Classes by colour and size: plastic (blue), cardboard (brown), metal (grey), glass (green).
- Fixed: arm speed 1.0 (MoveIt scaling), in-position check on.

## Experiment plan (teacher, 9 Nov: tuning first, then the main experiment)

| Step | What changes | Fixed | Speeds (m/s) | Metrics | Runs | Time |
|---|---|---|---|---|---|---|
| 1. Kp tuning | Kp 0.1 / 0.3 / 0.5 / 0.7 / 1.0 | 10 Hz, 640×480 | 0.1, 0.3, 0.5 | sorted/min, grip accuracy, time per pick (+ position error, lag) | 15 | ~40 min |
| → choose best Kp | | | | | | |
| 2. Frame rate tuning | 2 / 5 / 15 / 30 Hz (10 Hz from step 1) | best Kp, 640×480 | 0.1, 0.3, 0.5 | position error, lag, sorted/min, grip accuracy, time per pick | 12 | ~30 min |
| → choose best frame rate | | | | | | |
| 3. Image size tuning | 160×120 / 320×240 / 960×720 / 1280×960 | best Kp, best frame rate | 0.1, 0.3, 0.5 | position error, lag, sorted/min, grip accuracy, time per pick | 12 (+3 if best ≠ 10 Hz) | ~30 min |
| → choose best image size | | | | | | |
| 4. Main experiment | belt speed | the tuned values | 0.1, 0.3, 0.5 | sorted/min, grip accuracy, time per pick | 3 × 30 min | ~2 h |
| **Total** | | | | | **42** | **~3¾ h** |

**Every run:** objects arrive every **5 s** at every speed (`SECONDS_APART=5`, gap = speed × 5 s); seed 1 (same objects, same order; teacher: one run per setting is enough); 20 objects per tuning run, ~360 in the 30-min runs; headless; logger on.

**Command (example, step 1):**
`SECONDS_APART=5 OBJECTS=20 SEEDS=1 SPEEDS="0.1 0.3 0.5" scripts/run_series.sh tune_kp0.7 kp:=0.7`

**Before step 1 (code, shown in chat first):**
1. Camera logger in the repo, read-only belt; `CAMERA_CHECK=1` option in `run_series.sh`.
2. Short test in Gazebo with everything on.

**Before step 4:** spawner removes each object ~60 s after spawning (bins hold ~50, would get ~90 each); run timeout as a setting (now 10 min).

## Metrics
| Metric | What it measures |
|---|---|
| Sorted per minute | objects in own bin × 60 / run time: how much the system gets done |
| Grip accuracy (mm, lower is better) | gripper vs object centre when the fingers touch (teacher's main metric) |
| Time per pick (s) | first move to object in bin: how long the arm needs per object ("arm speed") |
| Position error (mm) | perception's position vs Gazebo's true position at the image time: camera precision |
| Lag (ms) | image taken → detection ready: how old the camera's information is |
| Why the rest failed | **dropped** (gripped, then lost: precision) / **too late** (left the pick zone before it was gripped: speed). Explanation only. Written by `metrics.py` as the CSV column `reason`; the exact step stays in `failure` |

Sorted per minute and time per pick are printed after each run (`run_series.sh`).

## Earlier results (8–9 Nov, old setup: 10 objects, 7 s apart)
- Kp: grip error at 0.4–0.5 m/s ~41 mm (Kp 0.1) → 5–7 mm (Kp 0.7–1.0); in bin 64 → 141 of 150.
- Camera at Kp 0.7: grip barely changes; only 160×120 and 2 Hz worse. Camera test (10 Hz, 640×480, 0.5 m/s): position error 1.1 mm, lag 17 ms.
- Spacing tests at 0.1 / 0.3 / 0.5 m/s, Kp 0.7, 20 objects: 4 s → 11.9 / 12.2 / 10.1 sorted/min (objects lost, planner stuck at 0.5); **5 s → 11.2 / 12.0 / 10.6 (20/20, 20/20, 17/20)**; 6 s → 9.5 / 8.6 / 8.6. The arm's limit is ~12/min. 5 s chosen.

## Experiment 2 (optional, if time)
- Stop-and-go belt: belt runs until 5 objects are in the pick zone, stops, the arm sorts all 5, belt restarts.
- Compare with the moving belt: grip accuracy (still objects = upper limit) and sorted per minute.
- Needs code changes, as a separate mode: pick_place controls the belt in batches; tracker must add up how far the belt really moved.

## Limitations (for the report)
- Runs are not fully identical: OMPL plans at random and sim timing varies, so one run per setting can swing.
- Planner can get stuck after a failed pick (OMPL self-collision paths); not seen at 5 s spacing, but possible in long runs. A 3-try retry loop gave no clear gain.
- Touch time in the metric comes from the finger lag model, not a measurement.
- New objects slip briefly after spawning (~19 mm at 0.5 m/s).
- Simulation only: exact camera model, no real motors.
