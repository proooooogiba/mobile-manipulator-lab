from itertools import pairwise

AXES = ("waist", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "tool_roll")
HOME = (0.0,) * 6
KEYS = [
    (0.0, HOME),
    (2.6, (-1.05, 0.43, 0.22, -0.70, 0.54, 1.10)),
    (5.0, (0.05, -0.29, -0.39, 0.56, -0.42, -0.25)),
    (7.8, (1.15, 0.36, 0.26, 1.00, 0.70, -1.20)),
    (10.2, (0.45, -0.20, -0.53, -0.28, 0.05, 0.20)),
    (12.0, HOME),
]
# Simulation seconds, RC1 steering and RC3 throttle in microseconds.
DRIVE = [
    (0, 1500, 1630),
    (3, 1820, 1690),
    (5, 1500, 1630),
    (7, 1180, 1690),
    (9, 1500, 1610),
    (11, 1500, 1500),
]


def targets(t):
    for (start, a), (end, b) in pairwise(KEYS):
        if t <= end:
            u = (t - start) / (end - start)
            s = u * u * (3 - 2 * u)
            return tuple(x + s * (y - x) for x, y in zip(a, b))
    return HOME
