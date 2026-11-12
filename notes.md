# Notes

## System
- Belt → one fixed camera upstream (camera zone, sees y 0.48–1.52) → tracker (memory) → UR5e with own gripper picks in the pick zone (y −0.30 to −1.15) → four bins.
- Classes by colour and size: plastic (blue), cardboard (brown), metal (grey), glass (green).
- Fixed: arm speed 1.0 (MoveIt scaling), in-position check on, Pilz LIN acceleration 95 %.
- Two ways to run the belt:
  - **Moving belt:** constant speed, objects one by one. The arm catches the object furthest downstream at a planned time and place. Timing: MoveIt's planned move times + settling 3τ (τ = 1/(Kp × 100)) + `REPORT_DELAY` 0.07 s (measured) + the catch overhead (measured at startup by a practice catch, 0.27–0.47 s).
  - **Stop-and-go:** the belt moves a planned distance until a batch of 5 stands in the pick zone (2 m/s² ramps), stops, the arm sorts the batch nearest-first with no deadline, then the belt moves again. Objects 0.18 m apart (5 fit in the zone).
- Bins are emptied like on a real line: each object is removed `REMOVE_AFTER` s after it lands in a bin or on the floor.

## Experiment plan (11 Nov)

**Idea:** the tuning chooses the settings (Method); one 30-min run per belt with the best values from the tuning gives the results (Results). Speed is tuned (steps 4–5), not a separate variable in the main experiment.

**Every tuning run:** 40 objects, seed 1, `REMOVE_AFTER=20`, `CAMERA_CHECK=1`, headless. Each step uses the best values from the steps before.
**Rule for steps 1–3 (at the edge):** highest sort success → highest sorted/min → better grip accuracy → shorter time per pick. No 95 % limit: at the edge every setting may miss more than 5 %.
**Rule for steps 4–5 (the operating point; set beforehand, teacher's suggestion):** highest sorted/min with **sort success ≥ 95 %** (at most 2 of 40 missed); if tied, better grip accuracy.

| Step | What is tuned | Belt | Values | Speed | Spacing | New runs |
|---|---|---|---|---|---|---|
| 1 | Kp | moving | 0.6 / 0.8 / 1.0 | 0.6 m/s | 4 s | 3 |
| 2 | Frame rate | moving | 5 / 10 / 15 / 30 Hz | 0.6 m/s | 4 s | 3 (10 Hz from step 1) |
| 3 | Image size | moving | 320×240 / 640×480 / 960×720 / 1280×960 | 0.6 m/s | 4 s | 3 (640×480 from step 1) |
| 4 | Stop-and-go belt speed | stop-and-go | 1.0 / 1.3 / 1.6 m/s (0.4 known: `sg_cmp2`) | tuned | 0.18 m (fixed) | 3 |
| 5 | Moving belt speed × spacing | moving | 0.2 / 0.4 / 0.6 m/s × 5 / 4.5 / 4 / 3.5 s | tuned | tuned | 12 (0.6 m/s, 4 s from steps 1–3) |
| **Total** | | | | | | **24 runs, ~1.5–2 h** |

- Steps 1–3 run at the edge of the system (moving belt, 0.6 m/s, 4 s apart): a worse setting loses more objects there, and what works at 0.6 m/s works at the slower speeds. Their values are used for stop-and-go too, so both belts are comparable.
- Kp stops at 1.0: Gazebo moves a joint Kp × the remaining error each step; above 1.0 it overshoots.
- Stop-and-go: with a 0.9 m move and 2 m/s² ramps, the belt cannot go faster than √(a·d) ≈ 1.34 m/s, so 1.6 m/s gives the same moves as ~1.34: it shows that a higher setting brings no gain.
- 30-min tuning runs would take ~15–16 h instead of ~2 h; not needed to choose a setting. If two settings are within ~0.2/min, rerun only those two with 120 objects.

**Main experiment:**

| Run | Belt | Setting | Objects | Seed | About |
|---|---|---|---|---|---|
| A | Moving belt | best speed and spacing (step 5) | 420 | 2 | 28–30 min |
| B | Stop-and-go | best speed (step 4) | 420 | 2 | 30 min |

Both with the settings from steps 1–3, `REMOVE_AFTER=20`, `RUN_TIMEOUT=3600`. Same objects for both (same seed and count), a seed the tuning did not use.

**Report:**

| Section | Contents |
|---|---|
| Method: setup | cell, robot, gripper, camera, perception; both belts and how each works (tracker, pick order, timing, distance-planned stops, emptying the bins) |
| Method: metrics | definitions of the metrics below |
| Method: experiment design | Kp and camera tuned at the edge (0.6 m/s, 4 s apart); operating point chosen with the 95 % threshold set beforehand; tuning order and rules; 40 objects per tuning run; main runs' protocol |
| Method: tuning | five tables (Kp, frame rate, image size, stop-and-go speed, moving belt speed × spacing), chosen value marked; camera error and lag in the frame rate and image size tables |
| Results | the two 30-min runs: one table with both belts + missed per hour; sorted/min per 5-min window |
| Discussion | level throughput but different reliability; misses mean manual work and lost material; why (timing vs waiting); industry practice; limitations |

## Metrics

**Main runs:**

| Metric | What it measures |
|---|---|
| Sorted per minute | objects in own bin × 60 / run time: throughput (main metric) |
| Sort success (%) | objects in own bin / all objects: reliability. Report together with sorted/min: missed objects fall on the floor and need manual pick-up |
| Missed per hour | objects not sorted per hour of running ≈ manual pick-ups (from sorted/min and sort success) |
| Grip accuracy (mm, median) | gripper vs object centre when the fingers touch. Split in the analysis: **across the belt** (\|actual_x − start_x\|, pure positioning, same meaning on both belts) and **along the belt** (positioning + timing: catch timing on the moving belt, stop timing on stop-and-go) |
| Time per pick (s) | first move to object in bin: how long the arm needs per object |
| Why the rest were not sorted | **dropped** (gripped, then not in its bin) / **too late** (never gripped). CSV column `reason`; the exact step is in `failure` |

**Tuning only:** camera position error (mm, perception vs Gazebo at the image time) and lag (ms, image taken → detection ready), from `scripts/camera_check.py`.

Not used in the comparison: `tracking_error_mm` (arm vs commanded point), `release_error_mm` (same on both belts), `belt_speed` (stop-and-go writes 0.0; take the speed from the run name).

## Results so far (11 Nov, Kp 1.0, 10 Hz, 640×480)

| Run | Belt, setting | Objects | In its bin | Sorted/min | Grip (mm) | Time per pick |
|---|---|---|---|---|---|---|
| `mb_cmp2` | moving, 0.4 m/s, 4 s apart | 40 | 38/40 (95 %) | 14.0 | mean 4.7 | 3.9 s |
| `sg_cmp2` | stop-and-go, 0.4 m/s | 40 | 40/40 | 13.7 | mean 3.2 | 3.7 s |
| `mb_max35` | moving, 0.4 m/s, 3.5 s apart | 40 | 33/40 (82.5 %) | 13.7 | median 5.2 | 4.0 s |
| `mb_cal4s` | moving, 0.4 m/s, 4 s apart | 20 | 20/20 | 14.6 | median 4.2 | 3.9 s |
| `mb_v07` | moving, 0.7 m/s, 5 s apart | 20 | 19/20 | 11.5 (12 fed) | median 9.2 | 4.1 s |
| `sg_b` | stop-and-go, 1.3 m/s | 20 | 20/20 | 14.2 | median 8.6 | 3.6 s |

- Both belts are limited by the arm (3.6–4.0 s per pick): about 14–14.6 sorted/min. The moving belt needs ≥ 4 s between objects at 0.4 m/s; at 3.5 s it falls behind and skips objects.
- Grip accuracy across the belt is the same on both (0.8–0.9 mm); almost all the error is along the belt.
- A faster moving belt does not sort more (the time between objects sets the feed); it costs grip accuracy and room to recover.

## Earlier results (8–10 Nov, old setup and timing; replaced)
- Kp: grip error at 0.4–0.5 m/s ~41 mm (Kp 0.1) → 5–7 mm (Kp 0.7–1.0); in bin 64 → 141 of 150.
- Camera at Kp 0.7: grip barely changes; only 160×120 and 2 Hz worse. Camera test (10 Hz, 640×480, 0.5 m/s): position error 1.1 mm, lag 17 ms.
- Spacing tests at 0.1 / 0.3 / 0.5 m/s, Kp 0.7, 20 objects: 4 s → 11.9 / 12.2 / 10.1 sorted/min; 5 s → 11.2 / 12.0 / 10.6; 6 s → 9.5 / 8.6 / 8.6. 5 s chosen then (old timing: `down_time` 1.0 s and `settle_margin` 0.6 s were guesses from Kp 0.1, so each pick waited ~1 s).

## Limitations (for the report)
- One main run per belt: no repeats. The 5-min windows show the spread within a run; a second seed would make the comparison stronger.
- Runs are not fully identical: OMPL plans at random and sim timing varies with the VM's load.
- The catch overhead (planning, collision check, Gazebo read: 0.27–0.47 s) varies with the number of tracked objects and the load; it is measured once per run at startup. Industrial systems avoid this with conveyor tracking (belt encoder, the robot moves with the object).
- Stop-and-go: objects stop v × ~8 ms further than the tracker assumes (a delay between the speed command and Gazebo applying it; cause not found). ~3 mm at 0.4 m/s, ~10 mm at 1.3 m/s. Not corrected; a real belt would use an encoder.
- Flat parallel fingers: cylinders (metal, glass) gripped ≥ 10 mm off centre slip out. V-shaped fingertips would centre them.
- The touch time in the grip metric comes from the finger lag model, not a measurement.
- Sim time vs real time: the VM runs the sim at ~30–80 % of real time; all times are sim time.
- Simulation only: exact camera model, no real motors, no belt encoder.
