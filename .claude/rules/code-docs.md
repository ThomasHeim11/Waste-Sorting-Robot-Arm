# Rules for comments and docstrings in the code

Goal: every line can be explained at the exam. Comments are short, plain and precise.

## Module docstring (top of each file)

- First line: what the file does, in one sentence.
- Then 1–2 sentences on how, only if the name does not say it.
- For a ROS node, end with its topics:
  `Subscribes:`, `Publishes:`, one line per item: name (type): what it is.
- Parameters are explained where `__init__` declares them, not at the top.
- No glossary of terms at the top: explain each term where the code uses it.

## Function docstrings

- First line: what the function does or returns, in one sentence.
- Then at most 2 short sentences on *why*, only if the code does not show it.
- No `Parameters:` / `Returns:` sections. Name the units in the sentence instead: "(m)", "(s)", "(sim time, s)".
- Exception: `gripper.py` keeps its numpy-style docstrings.

## Line comments

- Add one where a step is not obvious: a formula, a timing trick, a ROS or MoveIt detail.
- Say why, or what a term means: "IK finds the joint angles that put the gripper at a pose."
- Explain a term in plain words the first time a function uses it (IK, quaternion, trajectory, planning scene, sim time).
- Never repeat what the code already says (`x = x + 1  # add one to x`).
- No history: no "it was 5.0 s before", no "see notes.md". Only the reason that holds now.
- Put the comment on the line above the code, or at the end of a short line.

## Constants

- One comment per constant or group: what it is, its unit, and why that value if it is not obvious.
- Example: `SETTLE_MARGIN = 0.6  # go down this much early (s): the arm reports done 0.2-0.4 s late`

## Style

- Plain English, short words. At most about 25 words per sentence.
- Lines at most 99 characters (the ROS 2 flake8 limit).
- Use the same name for the same thing everywhere (e.g. always "catch point", "grip lag", "pick zone").
- When changing only comments, check that the code is unchanged (the syntax tree without docstrings is identical).
