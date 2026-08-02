"""
generate_track_texture.py

Generates a fixed (deterministic) closed-loop track as a PNG, meant to be
used as the baseColorMap texture on a Webots Plane floor of size FLOOR_SIZE
x FLOOR_SIZE (meters). Also prints the world-space (x, y) start position and
heading for the robot, in the same convention Webots uses to map a Plane's
UV coordinates to world coordinates: image (0,0) [top-left] -> world
(-FLOOR_SIZE/2, +FLOOR_SIZE/2), image (W,H) [bottom-right] ->
world (+FLOOR_SIZE/2, -FLOOR_SIZE/2). i.e. image x -> world x (East),
image y -> world -y (image "down" is world "South" / -Y).

NOTE: Webots' exact Plane UV winding cannot be verified without opening
Webots itself. If the robot doesn't sit on the line on first load, the
fastest fix is to drag it onto the visible line in the Webots GUI (Translate
tool) rather than debugging the math -- see README_WEBOTS.md.
"""

import math
import random

import pygame

IMG_SIZE = 1024
FLOOR_SIZE = 2.0  # meters, must match the Plane { size FLOOR_SIZE FLOOR_SIZE } in the .wbt
# 10px * (2000mm / 1024px) ~= 19.5mm real line width. The 5 Webots cameras
# span 60mm (see sensor y-offsets in the .wbt), so line_width/sensor_span
# ~= 0.32 here -- matching the pygame training ratio (line_width=14px /
# sensor_span=44px = 0.318 in line_follower_env.py). The old value (22px,
# ratio ~0.72) made the line wide enough to sit under nearly the whole
# sensor bar at once, producing states (e.g. "all sensors mid-dark") that
# never occurred during training and fell back to the untrained default
# action. Keep this ratio in mind if you ever change the sensor spacing.
LINE_WIDTH_PX = 10  # ~ 2 cm real line width at this scale
SEED = 7


def catmull_rom(points, samples_per_segment=24):
    pts = points
    n = len(pts)
    out = []
    for i in range(n):
        p0 = pts[(i - 1) % n]
        p1 = pts[i % n]
        p2 = pts[(i + 1) % n]
        p3 = pts[(i + 2) % n]
        for t in [j / samples_per_segment for j in range(samples_per_segment)]:
            t2, t3 = t * t, t * t * t
            x = 0.5 * ((2 * p1[0]) + (-p0[0] + p2[0]) * t +
                       (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2 +
                       (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3)
            y = 0.5 * ((2 * p1[1]) + (-p0[1] + p2[1]) * t +
                       (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2 +
                       (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3)
            out.append((x, y))
    return out


def generate_track(img_size, n_control=8, margin=110, seed=SEED):
    rng = random.Random(seed)
    cx, cy = img_size / 2, img_size / 2
    rx, ry = img_size / 2 - margin, img_size / 2 - margin
    control = []
    for i in range(n_control):
        ang = 2 * math.pi * i / n_control
        jitter = rng.uniform(0.55, 1.0)
        control.append((cx + math.cos(ang) * rx * jitter,
                         cy + math.sin(ang) * ry * jitter))
    return catmull_rom(control)


def img_to_world(px, py, img_size, floor_size):
    """Map image pixel coords to Webots world (x, y), per the convention in
    this file's docstring."""
    wx = (px / img_size - 0.5) * floor_size
    wy = -(py / img_size - 0.5) * floor_size
    return wx, wy


def main():
    pts = generate_track(IMG_SIZE)

    surf = pygame.Surface((IMG_SIZE, IMG_SIZE))
    surf.fill((255, 255, 255))
    ipts = [(int(x), int(y)) for x, y in pts]
    pygame.draw.lines(surf, (15, 15, 15), True, ipts, LINE_WIDTH_PX)
    for p in ipts:
        pygame.draw.circle(surf, (15, 15, 15), p, LINE_WIDTH_PX // 2)

    out_path = "worlds/textures/track.png"
    pygame.image.save(surf, out_path)
    print(f"Saved {out_path} ({IMG_SIZE}x{IMG_SIZE}px, "
          f"floor_size={FLOOR_SIZE}m, line_width={LINE_WIDTH_PX}px)")

    # Start pose: first track point, heading toward a point a bit further
    # along the loop (matches the pygame env's reset() convention).
    p0 = pts[0]
    p_ahead = pts[6]
    wx0, wy0 = img_to_world(*p0, IMG_SIZE, FLOOR_SIZE)
    wx1, wy1 = img_to_world(*p_ahead, IMG_SIZE, FLOOR_SIZE)
    heading = math.atan2(wy1 - wy0, wx1 - wx0)  # radians, world convention (0 = +x / East)

    print(f"\nRobot start pose (world coords, meters / radians):")
    print(f"  x = {wx0:.4f}")
    print(f"  y = {wy0:.4f}")
    print(f"  heading (yaw, radians, 0=+X) = {heading:.4f}")


if __name__ == "__main__":
    main()
