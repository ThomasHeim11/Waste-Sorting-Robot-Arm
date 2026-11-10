# Notes

## System
- Moving belt → one fixed camera upstream (camera zone) → tracker (memory) → UR5e with own gripper picks in the pick zone → four bins.
- Classes by colour and size: plastic (blue), cardboard (brown), metal (grey), glass (green).
- Fixed: arm speed 1.0 (MoveIt scaling), in-position check on.

## Experiment 1 plan (teacher, 9 Nov: tuning first, then the main experiment)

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

## Experiment 2: scenario comparison (teacher, 9 Nov: a good idea, do it)
**The scenario:** a recycling plant has one robot arm on a conveyor belt and must choose how to run the belt. Which option sorts more objects per minute, and what does it cost in grip accuracy?

Compare two ways to run the belt, with the same tuned system (Kp 0.9 + chosen camera):

| Scenario | How objects reach the arm | Main metric |
|---|---|---|
| A. Moving belt | One by one, 5 s apart, the belt never stops (as in Experiment 1) | sorted per minute |
| B. Stop-and-go | The belt brings 5 objects to the pick zone, stops, the arm sorts all 5, the belt starts again | sorted per minute |

- Also measured: grip accuracy, time per pick, why the rest failed.
- **How to compare: best against best.** Run each option at 0.1, 0.3 and 0.5 m/s, find each option's best belt speed (most sorted per minute), then compare best A against best B. Report the per-speed table too.
- **Decision rule (proposed; confirm before the runs):** 1) more sorted per minute wins; 2) if within ~0.5 per minute, better grip accuracy wins. The answer may depend on the belt speed.
- So far (Kp 0.9): A = 11.2 / **12.0** / 10.3 sorted/min at 0.1 / 0.3 / 0.5 m/s (best 12.0 at 0.3 m/s); B = 10.7 at 0.3 m/s, 0.1 and 0.5 not run yet (expect its best at 0.5 m/s: batches arrive sooner, objects still stand still when gripped).
- Same objects (seed 1, 20 per run), same belt speeds (0.1 / 0.3 / 0.5 m/s), one run per scenario and speed.
- Stop-and-go puts objects 0.18 m apart, so 5 fit in the 0.85 m pick zone. This is part of its design and one of its advantages: a moving belt cannot handle objects that close (the arm falls behind, and neighbours block catches). Each scenario runs the way it works best; say so in Methods.
- First test (Kp 0.9, 0.3 m/s): stop-and-go 20/20, **10.7 sorted/min**, grip 1.5 mm; moving belt 20/20, **12.0/min**, grip 3.9 mm. Stopping grips more precisely; moving sorts more per minute (the arm waits while the belt brings a batch).
- The stop-and-go tracker adds up the belt's real travel, with a 27 ms delay before each speed change (measured; without it the objects stopped 8 mm further than assumed).

## Limitations (for the report)
- Runs are not fully identical: OMPL plans at random and sim timing varies, so one run per setting can swing.
- Planner can get stuck after a failed pick (OMPL self-collision paths); not seen at 5 s spacing, but possible in long runs. A 3-try retry loop gave no clear gain.
- Touch time in the metric comes from the finger lag model, not a measurement.
- New objects slip briefly after spawning (~19 mm at 0.5 m/s).
- Simulation only: exact camera model, no real motors.
