"""Paths of the scripted cars and the steering that follows them. No CARLA in here, so it can be tested alone:
python traffic.py
"""
import math

import lot

WHEELBASE, MAX_STEER = 2.6, math.radians(60)      # rad at CARLA steer 1.0, roughly, for the small cars used here


def oncoming_path():
    """(points, reverse) of a car on the westbound lane of aisle A."""
    return [(62.0 - 0.5 * i, 1.75) for i in range(190)], False


def parking_path(stall, radius=5.5, start=30.0):
    """Reverse into a stall south of its aisle: arc, then straight. Rear axle positions, the car faces the aisle."""
    s = lot.BY_ID[stall]
    y0 = s.y + s.d / 2 - 0.9
    pts = [(s.x + radius * (1 - math.sin(math.radians(a))), y0 + radius * math.cos(math.radians(a)))
           for a in range(int(start), 91, 3)]
    return pts + [(s.x, y0 - 0.25 * i) for i in range(1, int((y0 - (s.y - 1.3)) / 0.25) + 1)], True


def start_pose(path, reverse):
    (x, y), (u, v) = path[0], path[1]
    return x, y, math.atan2(v - y, u - x) + (math.pi if reverse else 0.0)


def follow(path, reverse, x, y, th, i, look=1.6):
    """(front wheel angle, new index, distance left) by pure pursuit; x, y: rear axle, i: index reached so far."""
    while i < len(path) - 1 and math.hypot(path[i][0] - x, path[i][1] - y) < look:
        i += 1
    left = math.hypot(path[i][0] - x, path[i][1] - y) + sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(path[i:], path[i + 1:]))
    dx, dy = path[i][0] - x, path[i][1] - y
    a = math.atan2(dy, dx) - th - (math.pi if reverse else 0.0)
    if left < 0.5 or math.cos(a) < 0:
        return 0.0, i, 0.0 if math.cos(a) < 0 else left
    k = 2 * math.sin(a) / max(math.hypot(dx, dy), 0.5)
    return math.atan(WHEELBASE * k) * (-1 if reverse else 1), i, left


if __name__ == "__main__":
    for path, reverse in (oncoming_path(), parking_path("A_S10")):
        x, y, th = start_pose(path, reverse)
        i, off = 0, 0.0
        for n in range(4000):
            d, i, left = follow(path, reverse, x, y, th, i)
            if left < 0.1:
                break
            v = -0.05 if reverse else 0.05
            assert abs(d) < 0.9, "steering beyond the limit"
            x, y, th = x + v * math.cos(th), y + v * math.sin(th), th + v * math.tan(d) / WHEELBASE
            off = max(off, min(math.hypot(x - a, y - b) for a, b in path))
        print("ends at %.2f %.2f heading %.1f deg, at most %.2f m off the path" % (x, y, math.degrees(th), off))
        assert left < 0.1 and off < 0.35
