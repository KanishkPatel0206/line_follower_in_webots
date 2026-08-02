# Line Follower — Webots

Restructured to match your `panda` project's conventions: a top-level
project folder with `worlds/`, `controllers/`, and `webots.yaml` directly
inside it, `EXTERNPROTO` imports for library assets (`Floor`,
`TexturedBackground`) instead of hand-built floor/lighting geometry, and
the controller launched by name (no manual "extern" terminal step).

## ⚠️ Not yet opened in Webots — please verify

I don't have Webots installed in my sandbox, so unlike the pygame version
(fully run and tuned), **this world hasn't been visually tested**. Built
carefully against the official docs and against the structure of your
`panda` project, but a few things are best-guess — see the checklist below.

## Folder layout

```
line_follower/
  webots.yaml
  worlds/
    line_follower_world.wbt
    textures/track.png
  controllers/
    line_follower_controller/
      line_follower_controller.py
      qtable.pkl
  generate_track_texture.py        (regenerates track.png; run outside Webots)
```

Note: your `panda` project has a top-level `controllers/Makefile` — that's
specific to compiled C/C++ controllers (it recurses into each controller's
own `Makefile` to build it). Our controller is Python, which Webots runs
directly with no compile step, so there's nothing to add there.

## How to run

1. Open `worlds/line_follower_world.wbt` in Webots.
2. Press ▶ Play. The robot's `controller` field is set to
   `"line_follower_controller"` (matching the folder name), so Webots
   launches it automatically — same as `Panda { controller
   "panda_arm_demo" }` in your reference world.
3. Watch the Console pane in Webots for sensor/action printouts every
   30 steps.

If you'd rather run it from your own terminal/IDE for interactive
debugging instead of letting Webots launch it, change the Robot's
`controller` field to `"<extern>"` and run
`python controllers/line_follower_controller/line_follower_controller.py`
after pressing Play — that's the pattern your `dof_arm_world.wbt` used.

## Checklist for the first run

- **Does the robot sit on the black line?** Using the official `Floor`
  PROTO with `tileSize == size` should map `track.png` 1:1 across the
  floor without repeating, but the exact start coordinates were computed
  offline, not GUI-verified. If it's off the line, drag it on with the
  Translate tool.
- **Do the wheels spin the right way for "forward"?** If it drives
  backward, swap the `left_wheel_motor` / `right_wheel_motor` velocity
  signs in the controller.
- **Do sensor readings make sense?** Console printout should show `obs`
  values rising toward 1.0 over the line, near 0 off it. If inverted or
  flat, check the `Camera` `rotation 0 1 0 1.5708` fields (meant to point
  straight down) — double-click a camera's overlay in Webots to see what
  it's actually looking at.
- **Does it roll smoothly without tipping?** If not, nudge the caster
  ball's height (`translation 0.035 0 -0.017` on the `"caster"` Solid)
  so it and both wheels touch the floor evenly.

## About the Q-table

`qtable.pkl` is the same file trained in the pygame simulator — a
sim-to-sim starting point, not yet tuned to Webots' physics. Once the
checks above pass, either port `line_follower_env.py`'s constants
(wheelbase, sensor offset/span, max speed) to match this robot exactly
and retrain there, or train directly against Webots by swapping the
pygame `step()` calls for `robot.step(timestep)` calls in the same
Q-learning loop.

## Regenerating the track

`generate_track_texture.py` uses a fixed seed (`SEED = 7`) so the image
and the robot's start pose in the `.wbt` stay in sync. Change the seed
or parameters, re-run it, and update the `Robot`'s `translation` /
`rotation` fields in the `.wbt` with the newly printed values.
