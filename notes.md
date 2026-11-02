## Notes

### World
- Predefined arm (5 joints) --> own two-finger parallel gripper
- World: a moving belt with bins behind the belt.

### Classes
- Plastic --> blue
- Paper --> brown
- Metal --> grey
- Glass --> green

### Plan after meeting the teacher (2 Nov)
**Decided:** moving belt (not a still one).
- Camera mounted over the belt as before.
- The system remembers the objects (tracking), so it can sort several on the belt at once.
- **Start position:** the arm starts in the default starting position (teacher's advice: the motors are at rest there).
- **Memory:** the objects are stored in an array (a list). Each entry holds the class, size, the position where it was seen and the time it was seen. The position now is predicted from that: y = y₀ + v·t. New images update an entry or add a new one; an entry is removed when the object is picked or has passed.

**Main metrics:**
1. **Belt speed** (what is varied)
2. **Accuracy over time = how precisely it picks up:** how far the gripper is from the object's real centre (mm) right before it grips, while the object moves

**Experiment:**
- Several runs at different belt speeds.
- **Default belt speed = the baseline, 0.1 m/s** (the lowest normal speed ~10 years ago). Slower and faster speeds are tried too.
- **Tune different parameters** and measure each one against the baseline. The teacher wants to see **what was tried**: a change that gives **no improvement is also a result** and goes in the report.
- **Same for every run:** Kp = 0.1 (Gazebo's default), in-position check on (the default).

| Parameter | Where | Default | Try | Expected effect |
|---|---|---|---|---|
| Belt speed | `belt_speed` (pick_place) | 0.1 m/s (baseline) | slower (e.g. 0.05) and faster (0.15, 0.2 …) | the main variable |
| Arm speed | `speed` (pick_place) | 0.4 | 0.4 / 0.7 / 1.0 | shorter pick → keeps up with a faster belt |
| Camera frame rate | `update_rate` (camera.xacro) | 10 Hz | e.g. 5 / 10 / 20 / 30 Hz | fresher position in the memory; heavier sim |
| Camera bandwidth (resolution) | `<width>`/`<height>` (camera.xacro) | 640×480 | e.g. 320×240 / 640×480 / 1280×960 | more pixels → more precise position (1 px ≈ 1.6 mm now); heavier sim |

- For each try, log: the setting, pick accuracy (mm), caught vs missed, and whether the camera actually delivered the frame rate (the VM may not keep up).

**Camera setup (teacher: all three are OK):**
- **Fixed camera over the belt** (now, the main setup): sees the whole see area all the time, so the memory gets new objects while the arm works. Industry standard for sorting on a belt.
- **Wrist camera** (on the arm): closer, so more precise, but only sees where the arm points; it cannot watch the belt while the arm carries an object to a bin.
- **Hybrid** (a possible try): the fixed camera finds and tracks; the wrist camera takes one look right before the grip and corrects the position. Tests directly whether pick accuracy improves.

**Baseline:**
- Lowest normal belt speed ~10 years ago: **0.1 m/s** (robotic waste sorting, ZenRobotics Heavy Picker: 0.1–0.6 m/s).
- **This is our starting point.** First make the system work at 0.1 m/s, then try to improve from there by tuning the parameters above. Tries that do not improve anything are reported too.

**Open questions:**
- Today the system works at 0.02 m/s. At 0.1 m/s: the object crosses the camera's view (~1 m) in ~10 s, enough for the arm to get ready (~5 s); but while the gripper closes (~1 s) the object moves ~10 cm, and one pick (~17 s) needs ~1.7 m between objects. Needs a faster gripper or conveyor tracking (the gripper moves with the belt while it grips), and a shorter pick cycle.

**Next steps (details in todo.md):**
1. Spawner with a steady stream of objects (fixed seed).
2. Memory (the array) for many objects, also after they have left the camera image.
3. Make it work at the starting point, 0.1 m/s: shorter pick cycle (arm speed, faster gripper, fewer steps), conveyor tracking if needed.
4. The experiment: belt speed around the default 0.1 m/s (slower and faster), plus the tuning tries.

**Done (2 Nov):** one branch `main` with the moving belt; default start position (arm pointing up); grip accuracy measured right before the grip; tested: still belt 4/4, moving belt (0.02 m/s) 4/4 caught, grip accuracy 1.2–1.8 mm (glass 6.5 mm).

#### Results
**Main experiment (moving belt), what we look for:**
- Belt speed: the default 0.1 m/s (the baseline), plus slower and faster speeds.
- Pick accuracy (mm, gripper vs the object's real centre right before the grip): how does it grow with belt speed?
- Also: how many objects are caught vs missed, and the prediction error (memory: y = y₀ + v·t vs the real position).
- Main question: how does pick accuracy change around the baseline (0.1 m/s), and how fast can the belt go before accuracy falls or objects are missed?


### Report
- Theory: what you did not know before


