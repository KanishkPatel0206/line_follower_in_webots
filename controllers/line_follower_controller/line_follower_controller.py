"""
line_follower_controller.py

Webots controller for LINE_FOLLOWER, launched automatically by Webots
itself (the Robot node's controller field is "line_follower_controller",
matching this folder name -- press Play in Webots and it starts on its
own, no separate terminal step needed).

Reuses the exact same state representation as the pygame training code
(train_qlearning.py / line_follower_env.py): 5 sensor readings in [0,1],
each discretized into N_BINS levels, packed into one integer state id,
looked up in the same qtable.pkl. This is a sim-to-sim transfer step —
the Q-table was trained in the pygame physics, not Webots physics, so
treat this as a starting point to validate the pipeline, not a
finished policy. If it under/overturns on corners, retrain with
line_follower_env.py's constants adjusted to match this robot's
wheelbase/sensor geometry, or fine-tune directly against Webots.

CALIBRATION NOTE: the discretized state only transfers correctly if the
Webots sensor readings land in roughly the same distribution the Q-table
was trained on. In particular, keep (real line width) / (sensor bar span,
i.e. the total spread of the 5 camera y-offsets in the .wbt) close to the
pygame env's ratio (line_width=14px / sensor_span=44px =~ 0.32 in
line_follower_env.py) -- see worlds/textures + generate_track_texture.py's
LINE_WIDTH_PX. If the line is proportionally too wide for the sensor
spacing, most/all sensors light up together and the robot lands in states
the Q-table never saw, silently falling back to the untrained default
action (see the "(UNTRAINED STATE -> default)" flag and fallback_rate in
the log below -- if that rate is high, this ratio is the first thing to
check).

RESET / RESPAWN: press "R" in the Webots 3D view (click into it first so
it has keyboard focus) to snap the robot back to its initial spawn
translation/rotation and clear its velocity/physics state -- a soft
respawn without literally deleting and re-inserting the node, which is
more robust and just as visually correct. This requires the robot to be
a Supervisor (see `supervisor TRUE` on the Robot node in the .wbt) since
a plain Robot controller cannot reposition itself.
"""

import pickle
import os

import numpy as np
from controller import Supervisor

N_BINS = 3  # must match train_qlearning.py
SENSOR_NAMES = ["sensor_left2", "sensor_left1", "sensor_center",
                "sensor_right1", "sensor_right2"]
MAX_SPEED = 6.0          # rad/s -- keep well under the motor's maxVelocity (30)
LOST_LINE_GRACE = 15     # control steps before triggering recovery spin
QTABLE_PATH = os.path.join(os.path.dirname(__file__), "qtable.pkl")

# Must match the Robot's translation/rotation fields in line_follower_world.wbt
INITIAL_TRANSLATION = [0.5463, -0.0000, 0.025]
INITIAL_ROTATION = [0, 0, 1, -1.8366]

RESET_KEY = ord("R")


def discretize(obs, n_bins=N_BINS):
    state = 0
    for v in obs:
        b = min(n_bins - 1, max(0, int(v * n_bins)))
        state = state * n_bins + b
    return state


def sensor_darkness(camera):
    """Average darkness (0=white..1=black) over the whole tiny camera image."""
    w, h = camera.getWidth(), camera.getHeight()
    img = camera.getImageArray()  # img[x][y] = [r, g, b], 0-255
    total, count = 0.0, 0
    for x in range(w):
        for y in range(h):
            r, g, b = img[x][y]
            total += (r + g + b) / 3.0
            count += 1
    brightness = (total / count) / 255.0 if count else 1.0
    return 1.0 - brightness


def action_to_wheel_speeds(action, max_speed=MAX_SPEED):
    fast, mid, slow = max_speed, max_speed * 0.55, max_speed * 0.05
    table = {
        0: (fast, fast),   # forward
        1: (mid, fast),    # soft left
        2: (slow, fast),   # hard left
        3: (fast, mid),    # soft right
        4: (fast, slow),   # hard right
    }
    return table[action]


def main():
    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())

    left_motor = robot.getDevice("left_wheel_motor")
    right_motor = robot.getDevice("right_wheel_motor")
    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    sensors = [robot.getDevice(name) for name in SENSOR_NAMES]
    for s in sensors:
        s.enable(timestep)

    keyboard = robot.getKeyboard()
    keyboard.enable(timestep)

    self_node = robot.getSelf()
    translation_field = self_node.getField("translation")
    rotation_field = self_node.getField("rotation")

    with open(QTABLE_PATH, "rb") as f:
        data = pickle.load(f)
    Q, n_bins = data["Q"], data.get("n_bins", N_BINS)
    print(f"Loaded Q-table: {len(Q)} states, n_bins={n_bins}")
    print("Click into the 3D view and press 'R' at any time to respawn "
          "the robot at its starting position.")

    lost_steps = 0
    step_count = 0
    reset_key_was_down = False
    default_action_count = 0   # steps where `state` wasn't in Q -> fell back to action 0
    decision_count = 0         # steps where a real Q-table lookup happened (excludes recovery spins)

    def reset_robot():
        nonlocal lost_steps, step_count, default_action_count, decision_count
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        translation_field.setSFVec3f(INITIAL_TRANSLATION)
        rotation_field.setSFRotation(INITIAL_ROTATION)
        self_node.resetPhysics()  # clears linear/angular velocity too
        lost_steps = 0
        step_count = 0
        default_action_count = 0
        decision_count = 0
        print("Robot respawned at initial position.")

    while robot.step(timestep) != -1:
        # Debounced reset: fire once per key-down, not once per timestep
        # the key happens to still be held.
        key_down = keyboard.getKey() == RESET_KEY
        if key_down and not reset_key_was_down:
            reset_robot()
            reset_key_was_down = True
            continue
        reset_key_was_down = key_down

        obs = [sensor_darkness(s) for s in sensors]
        step_count += 1

        if max(obs) < 0.15:
            lost_steps += 1
        else:
            lost_steps = 0

        if lost_steps > LOST_LINE_GRACE:
            # Recovery: spin slowly in place to re-acquire the line
            # rather than blindly driving forward off the track.
            left_motor.setVelocity(-MAX_SPEED * 0.3)
            right_motor.setVelocity(MAX_SPEED * 0.3)
            continue

        state = discretize(obs, n_bins)
        is_default = state not in Q
        action = int(np.argmax(Q[state])) if not is_default else 0
        decision_count += 1
        if is_default:
            default_action_count += 1
        vl, vr = action_to_wheel_speeds(action)
        left_motor.setVelocity(vl)
        right_motor.setVelocity(vr)

        if step_count % 30 == 0:
            default_rate = 100.0 * default_action_count / decision_count
            flag = "(UNTRAINED STATE -> default)" if is_default else ""
            print(f"step={step_count} obs={[round(v,2) for v in obs]} "
                  f"state={state} action={action} lost_steps={lost_steps} "
                  f"{flag} fallback_rate={default_rate:.0f}%")


if __name__ == "__main__":
    main()
