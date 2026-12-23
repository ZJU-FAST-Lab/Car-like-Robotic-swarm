"""Scenes, starts, goals and seeds of the replication (fixed before the first run).

Every pose is the rear axle of a car: x [m], y [m], yaw [rad], as in the upstream launch files.
"""
import math

import numpy as np

MAP_SIZE = 90.0
UP, DOWN, RIGHT, LEFT = 1.57, -1.57, 0.0, 3.14
N_BOXES = 48          # paper, Sec. VI-A: 48 obstacles in 90 m x 90 m
BOX_SIZE = 2.5        # not given in the paper, estimated from its Fig. 9
MIN_SPACING = 7.0     # between box centres
CLEAR_RADIUS = 12.0   # no box centre closer than this to a start or goal


def released(trial):
    """Upstream swarm.launch. Trial 0: its goals. Later trials: goals permuted within each side."""
    xs = [-35.0, -12.5, 12.5, 35.0]
    starts = [(x, -40.0, UP) for x in xs] + [(x, 40.0, DOWN) for x in xs]
    north, south = xs[::-1], xs[::-1]
    if trial > 0:
        rng = np.random.RandomState(1000 + trial)
        north = [xs[k] for k in rng.permutation(4)]
        south = [xs[k] for k in rng.permutation(4)]
    goals = [(x, 40.0, UP) for x in north] + [(x, -40.0, DOWN) for x in south]
    return starts, goals, None


def random_boxes(seed, half_x, half_y, keep_clear):
    rng = np.random.RandomState(seed)
    while True:
        boxes = []
        for _ in range(20000):
            p = rng.uniform((-half_x, -half_y), (half_x, half_y))
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= MIN_SPACING for q in boxes) and \
               all(math.hypot(p[0] - q[0], p[1] - q[1]) >= CLEAR_RADIUS for q in keep_clear):
                boxes.append((float(p[0]), float(p[1])))
                if len(boxes) == N_BOXES:
                    return boxes


def case(number, trial):
    """The three cases of the paper's Fig. 9 on a new random obstacle field for every trial."""
    if number == 1:      # five cars from one side to the other
        xs = [-30.0, -15.0, 0.0, 15.0, 30.0]
        starts = [(x, -40.0, UP) for x in xs]
        goals = [(-x, 40.0, UP) for x in xs]
    elif number == 2:    # eight cars from two sides (the starts and goals of swarm.launch)
        starts, goals, _ = released(0)
    else:                # eight cars from four sides
        a, b = 13.0, 16.0
        starts = [(-a, -40.0, UP), (a, -40.0, UP), (-a, 40.0, DOWN), (a, 40.0, DOWN),
                  (-40.0, -b, RIGHT), (-40.0, b, RIGHT), (40.0, -b, LEFT), (40.0, b, LEFT)]
        goals = [(-x, -y, yaw) for x, y, yaw in starts]
    half_x = 33.0 if number == 3 else 42.0
    boxes = random_boxes(100 * number + trial, half_x, 33.0, starts + goals)
    return starts, goals, boxes


def get(scene, trial):
    if scene == "released":
        return released(trial)
    if scene == "case3r":    # added after the first batches: case III on the released map
        starts, goals, _ = case(3, 0)
        shift = np.random.RandomState(2000 + trial).uniform(-0.5, 0.5, (len(starts), 2))
        return [(x + float(d[0]), y + float(d[1]), yaw) for (x, y, yaw), d in zip(starts, shift)], goals, None
    return case({"case1": 1, "case2": 2, "case3": 3}[scene], trial)
