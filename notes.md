## Notes

### World
- Predefined arm (5 joints) --> own two-finger parallel gripper
- World: a moving belt with bins behind the belt.

### Classes
- Plastic --> blue
- Cardboard --> brown
- Metal --> grey
- Glass --> green

### Plan after meeting the teacher (2 Nov)
**Decided:** moving belt (not a still one).
- One fixed camera over the belt, moved upstream (see Belt zones).
- The system remembers the objects (tracking), so it can sort several on the belt at once.
- **Start position:** the arm starts in the default starting position (teacher's advice: the motors are at rest there).
- **Memory (why):** so the arm does not wait at a fixed position. It picks each object as soon as it is free, anywhere in the pick zone. The camera sees, the memory remembers, the arm picks when ready.
- **Memory (how):** a list of tracks (class, size, where and when seen). Position now: y = y₀ + v·t. Kept in its own node (tracker), so it is always up to date while pick_place is busy moving the arm. New images update a track or add a new one; a track is removed when its object is caught or missed.

**Main metrics:**
1. **Belt speed** (what is varied)
2. **Accuracy over time = how precisely it picks up:** how far the gripper is from the object's real centre (mm) right before it grips, while the object moves

**Experiment:**
- Several runs at different belt speeds.
- **Default belt speed = the baseline, 0.1 m/s** (the lowest normal speed ~10 years ago). Slower and faster speeds are tried too.
- **Tune different parameters** and measure each one against the baseline. The teacher wants to see **what was tried**: a change that gives **no improvement is also a result** and goes in the report.
- **Same for every run:** arm speed 1.0 (pick_place's default `speed`: no scaling, the UR5e's own joint limits; 0.4 before 3 Nov), Kp = 0.1 (Gazebo's default), in-position check on (the default).
- **Teacher (3 Nov):** use one default arm speed; focus only on belt speed and the error over time (grip accuracy).

| Parameter | Where | Default | Try | Expected effect |
|---|---|---|---|---|
| Belt speed | `belt_speed` (pick_place) | 0.1 m/s (baseline) | slower (e.g. 0.05) and faster (0.15, 0.2 …) | the main variable |
| Camera frame rate | `update_rate` (camera.xacro) | 10 Hz | e.g. 5 / 10 / 20 / 30 Hz | fresher position in the memory; heavier sim |
| Camera bandwidth (resolution) | `<width>`/`<height>` (camera.xacro) | 640×480 | e.g. 320×240 / 640×480 / 1280×960 | more pixels → more precise position (1 px ≈ 1.6 mm now); heavier sim |
| Catch method | `catch` (pick_place) | early | line / early | memory: picking early vs a fixed catch line |
| Object gap | `gap` (spawner) | 0.35 m | e.g. 0.35 / 0.25 / 0.15 m | how close objects can be before catches fail |

- For each try, log: the setting, pick accuracy (mm), caught vs missed, and whether the camera actually delivered the frame rate (the VM may not keep up).

**Camera setup (teacher: all three are OK). Decided: one fixed camera for now.**
- **Fixed camera over the belt** (the main setup): sees the whole see zone all the time, so the memory gets new objects while the arm works. Industry standard for sorting on a belt.
- **Wrist camera** (on the arm): closer, so more precise, but only sees where the arm points; it cannot watch the belt while the arm carries an object to a bin.
- **Hybrid** (a possible try): the fixed camera finds and tracks; the wrist camera takes one look right before the grip and corrects the position. Tests directly whether pick accuracy improves.
- **Second fixed camera over the pick zone** (teacher: works in theory, what we have also works): would see knocked objects again and give a fresh position right before the grip, but the arm is then in the image. Optional.

### Belt zones (teacher agreed, 2 Nov)
The camera is moved upstream (camera y = +0.80), so it only sees the first part of the belt. The arm is never in the image.

| Zone | y (m) | At 0.1 m/s | What happens |
|---|---|---|---|
| See zone | +1.25 → +0.28 | 9.7 s | the camera finds every object as it is spawned (+1.10); tracks made |
| Gap | +0.28 → +0.20 | 0.8 s | the gripper and the held object stay out of the image |
| Pick zone | +0.20 → −0.70 | 9.0 s | the arm catches anywhere, as early as it is free (memory only) |
| Run-off | −0.70 → −1.25 | | out of reach: missed, falls off the end |

- Arm reach, measured with IK (2 Nov): the gripper can point down all the way across the belt from y +0.75 to −0.75, at every grip height (0.43 / 0.53 / 0.65 m). Symmetric, since the arm base is at y = 0.
- pick_start +0.20: set by the camera gap, not the reach (further upstream the gripper would be in the image).
- pick_end −0.70 (3 Nov: back from −0.55). 5 cm inside the reach limit. At −0.67 the arm once got stuck (no path back to the waiting pose); since then it goes straight from a catch to the bin. With −0.55 a plastic in the close test (gap 0.10 m) was given up at −0.42; it would have been caught at about −0.59.
- The gap is part of pick_start: the edge of the view minus the gripper and the object (half the longest object 5 cm + fingers ~2 cm). Same as industrial conveyor tracking (a pick window with start and end limits).
- Bins stay where they are. With the camera at +0.70 the arm over the glass bin (+0.375) would be at the edge of the image; moving the bins 0.3 m downstream would put the plastic bin out of reach (0.97 m from the base, reach ~0.88 m). So the camera goes to +0.80 instead: the view starts at +0.28 at belt height and +0.40 at 0.6 m, and the arm over the glass bin is out of the image.
- Waiting pose above pick_start: (0.40, +0.20, 0.65); at that height the view starts at about +0.43.
- Catch: when free, the object furthest downstream; aim where it will be in ~5 s; wait at pick_start if it is not there yet.

**Objects close together (teacher's question):**
- Today: the fingers always close across the belt (the only way on a moving belt without conveyor tracking: along the belt the object would hit a finger); other objects are boxes in MoveIt; the spawner keeps them apart (one row, `gap`).
- Problems: the open fingers can hit a neighbour beside it; a knocked object is no longer where its track says, and with the camera upstream nobody sees it again; an object turned across the belt (cardboard 10 cm) does not fit the 10 cm opening.
- Singulation as in industry: objects come one at a time with a minimum gap. `gap` is an experiment variable.
- "Too close" check: skip an object if another is inside the fingers' area at the catch time (logged).
- Grip check: finger width after closing (held vs empty grip).
- Free grip direction needs conveyor tracking (the gripper moves with the belt); later, or a possible improvement.

**Baseline:**
- Lowest normal belt speed ~10 years ago: **0.1 m/s** (robotic waste sorting, ZenRobotics Heavy Picker: 0.1–0.6 m/s).
- **This is our starting point.** First make the system work at 0.1 m/s, then try to improve from there by tuning the parameters above. Tries that do not improve anything are reported too.

**Open questions:**
- Today the system works at 0.02 m/s. At 0.1 m/s: the object crosses the camera's view (~1 m) in ~10 s, enough for the arm to get ready (~5 s); but while the gripper closes (~1 s) the object moves ~10 cm, and one pick (~17 s) needs ~1.7 m between objects. Needs a faster gripper or conveyor tracking (the gripper moves with the belt while it grips), and a shorter pick cycle.

**Next steps (details in todo.md):**
1. Zones: camera to y = +0.80, waiting pose above pick_start, spawner start in the see zone; bins stay (arm reach done: pick zone +0.20 → −0.70).
2. Tracker node: the memory in its own program, always up to date.
3. Pick early: intercept point instead of the fixed catch line (`catch:=line|early`).
4. Objects close together: "too close" check, grip check.
5. Make it work at 0.1 m/s: shorter pick cycle (faster gripper, fewer steps; arm speed stays 1.0), shorter swept boxes, conveyor tracking if needed.
6. The experiment: belt speed around the default 0.1 m/s (slower and faster), plus the tuning tries.

**Done (2 Nov):** one branch `main` with the moving belt only (still-belt code removed, kept as git tag `still-belt`); default start position (arm pointing up); grip accuracy measured right before the grip; stream spawner (`count`, `gap`, `seed`). Tested: stream of 10 at 0.02 m/s, 10/10 caught and in the right bin, grip accuracy 0.8–2.0 mm (one glass 7.2 mm).

#### Results
**Main experiment (moving belt), what we look for:**
- Belt speed: the default 0.1 m/s (the baseline), plus slower and faster speeds.
- Pick accuracy (mm, gripper vs the object's real centre right before the grip): how does it grow with belt speed?
- Also: how many objects are caught vs missed, and the prediction error (memory: y = y₀ + v·t vs the real position).
- Main question: how does pick accuracy change around the baseline (0.1 m/s), and how fast can the belt go before accuracy falls or objects are missed?


### Report
- Theory: what you did not know before


