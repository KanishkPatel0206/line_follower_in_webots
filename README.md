# Line Follower in Webots

A line-following robot in Webots, driven by a small lookup table (Q-table) that was trained in my separate [pygame simulator](https://github.com/KanishkPatel0206/LineFollower). It tests whether a policy learned in one simulator can be used in another.

![The track the robot follows](worlds/textures/track.png)

## How it works

1. Five downward-facing cameras act as line sensors.
2. Each reading is sorted into one of three levels: off, partly on, or on the line.
3. The five levels form a state number, and the Q-table gives the driving action for that state.
4. If the robot meets a state it never saw in training, it uses a default action and prints a note in the console.

## Run it

1. Open `worlds/line_follower_world.wbt` in Webots.
2. Press Play. The controller starts by itself.
3. Click the 3D view and press `R` to put the robot back at the start.

The controller needs `numpy`.

## Files

| File | Purpose |
|---|---|
| `worlds/line_follower_world.wbt` | The track and the robot |
| `controllers/line_follower_controller/line_follower_controller.py` | Reads the sensors and drives the wheels |
| `controllers/line_follower_controller/qtable.pkl` | The trained table |
| `generate_track_texture.py` | Redraws the track picture |

If you change the seed in `generate_track_texture.py`, copy the start position it prints into the `Robot` node of the world file.

## Known limits

- The table was trained with the pygame robot's size and speed, and has not been retrained for Webots.
- No success rate has been measured in Webots yet.
