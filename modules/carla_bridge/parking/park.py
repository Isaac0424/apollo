#!/usr/bin/env python3
"""Send the ego to a stall and report how the parking went.

  python park.py basic            one of the scenarios in lot.py
  python park.py --stall B_N13    any stall (--direction e|w: driving direction in its aisle)
  python park.py --list
"""
import argparse
import math
import os
import sys
import time

sys.path[:0] = ["/apollo", "/apollo/bazel-bin"]
from cyber.python.cyber_py3 import cyber
from modules.common_msgs.chassis_msgs import chassis_pb2
from modules.common_msgs.localization_msgs import localization_pb2
from modules.common_msgs.map_msgs import map_pb2
from modules.common_msgs.perception_msgs import perception_obstacle_pb2
from modules.common_msgs.planning_msgs import planning_pb2
from modules.common_msgs.routing_msgs import routing_pb2

import lot

MAP = "/apollo/modules/map/data/%s/base_map.bin" % lot.MAP_NAME


def lanes():
    m = map_pb2.Map()
    with open(MAP, "rb") as f:
        m.ParseFromString(f.read())
    return {l.id.id: [(p.x, p.y) for p in l.central_curve.segment[0].line_segment.point] for l in m.lane}


def project(pts, x, y):
    """(distance, s, heading) of the closest point of a polyline."""
    best, s = (1e9, 0.0, 0.0), 0.0
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy)
        t = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / n / n))
        d = math.hypot(x - a[0] - t * dx, y - a[1] - t * dy)
        if d < best[0]:
            best = (d, s + t * n, math.atan2(dy, dx))
        s += n
    return best


def at(pts, s):
    for a, b in zip(pts, pts[1:]):
        n = math.hypot(b[0] - a[0], b[1] - a[1])
        if s <= n:
            return a[0] + (b[0] - a[0]) * s / n, a[1] + (b[1] - a[1]) * s / n
        s -= n
    return pts[-1]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def corners(x, y, th):
    """Outline of the ego from its rear axle position (vehicle_param.pb.txt; 2.0 m body width without mirrors)."""
    c, s = math.cos(th), math.sin(th)
    return [(x + c * u - s * v, y + s * u + c * v) for u in (-1.058, 3.844) for v in (-1.0, 1.0)]


def box(x, y, th, front, back, half):
    c, s = math.cos(th), math.sin(th)
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in ((front, half), (front, -half), (-back, -half), (-back, half))]


def gap(p, q):
    """Distance between two convex outlines, 0 if they touch."""
    def side(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def separated(a, b):                          # an edge of a has all of b on its outside
        return any(all(side(a[i - 1], a[i], c) > 0 for c in b) for i in range(len(a)))

    def dist(c, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((c[0] - a[0]) * dx + (c[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        return math.hypot(c[0] - a[0] - t * dx, c[1] - a[1] - t * dy)
    if not separated(p, q) and not separated(q, p):
        return 0.0
    return min(dist(c, b[i - 1], b[i]) for a, b in ((p, q), (q, p)) for c in a for i in range(len(b)))


def clearance(x, y, th, obstacles):
    """(gap, id, position) of the closest obstacle to the body of the ego."""
    me, best = box(x, y, th, 3.844, 1.058, 1.0), (99.0, None, 0.0, 0.0)
    for o in obstacles:
        if math.hypot(o.position.x - x, o.position.y - y) < 9:
            q = box(o.position.x, o.position.y, o.theta, o.length / 2, o.length / 2, o.width / 2)
            best = min(best, (gap(me, q), o.id, o.position.x, o.position.y))
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="?")
    ap.add_argument("--stall")
    ap.add_argument("--direction", choices=["e", "w"], default="e")
    ap.add_argument("--timeout", type=float, default=240)
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list or not (a.scenario or a.stall):
        for k, s in lot.SCENARIOS.items():
            print("%-9s %s  %s" % (k, s.stall, s.note))
        return 0
    stall, direction = (a.stall, a.direction) if a.stall else lot.SCENARIOS[a.scenario][:2]
    s = lot.BY_ID[stall]
    net = lanes()
    target = s.aisle + ("_f" if direction == "e" else "_b")
    _, stall_s, _ = project(net[target], s.x, s.y)
    total = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(net[target], net[target][1:]))
    if stall_s < 12 or total - stall_s < 12:
        print("note: %s is close to the end of the aisle, Apollo's 15 m parking region may not fit" % stall)

    cyber.init()
    node = cyber.Node("parking_client_%d" % os.getpid())
    got = {}
    node.create_reader("/apollo/localization/pose", localization_pb2.LocalizationEstimate, lambda m: got.__setitem__("pose", m))
    node.create_reader("/apollo/canbus/chassis", chassis_pb2.Chassis, lambda m: got.__setitem__("chassis", m))
    node.create_reader("/apollo/routing_response", routing_pb2.RoutingResponse, lambda m: got.__setitem__("route", m))
    node.create_reader("/apollo/perception/obstacles", perception_obstacle_pb2.PerceptionObstacles,
                       lambda m: got.__setitem__("obstacles", m))
    node.create_reader("/apollo/planning", planning_pb2.ADCTrajectory, lambda m: got.__setitem__("plan", m))
    writer = node.create_writer("/apollo/routing_request", routing_pb2.RoutingRequest)
    t = time.time()
    while not ("pose" in got and "chassis" in got) and time.time() - t < 10:
        time.sleep(0.1)
    if "pose" not in got:
        print("FAIL: no localization, is the bridge running?")
        return 1
    p = got["pose"].pose
    x, y, th = p.position.x, p.position.y, p.heading
    near = sorted((d + 5 * abs(wrap(h - th)), k, q) for k, (d, q, h) in ((k, project(v, x, y)) for k, v in net.items()))
    _, start, start_s = near[0]

    req = routing_pb2.RoutingRequest()
    req.header.timestamp_sec, req.header.module_name, req.header.sequence_num = time.time(), "parking_client", 1
    for lid, q in ((start, start_s), (target, min(stall_s + 14.0, total - 0.5))):
        w = req.waypoint.add()
        w.id, w.s = lid, q
        w.pose.x, w.pose.y = at(net[lid], q)
    info = req.parking_info
    info.parking_space_id = stall
    info.parking_point.x, info.parking_point.y, info.parking_point.z = s.x, s.y, 0.0
    info.parking_space_type = (routing_pb2.ParkingSpaceType.PARALLEL_PARKING if s.kind == "PARALLEL"
                               else routing_pb2.ParkingSpaceType.VERTICAL_PLOT)
    for cx, cy in lot.polygon(s, lot.MARGIN):
        info.corner_point.point.add(x=cx, y=cy, z=0.0)
    time.sleep(1.0)                               # let the writer be discovered
    for _ in range(3):
        writer.write(req)
        t = time.time()
        while "route" not in got and time.time() - t < 4:
            time.sleep(0.1)
        if "route" in got:
            break
    if "route" not in got or got["route"].status.error_code != 0:
        print("FAIL: no route", got["route"].status if "route" in got else "(is routing running?)")
        return 1
    print("route: %.0f m to %s" % (got["route"].measurement.distance, stall))

    closest = (99.0, None, 0.0, 0.0)
    t0, last, still, gears, prev = time.time(), None, time.time(), 0, None
    while time.time() - t0 < a.timeout:
        time.sleep(0.1)
        p, ch = got["pose"].pose, got["chassis"]
        x, y, th = p.position.x, p.position.y, p.heading
        gears += prev is not None and ch.gear_location != prev
        prev = ch.gear_location
        if abs(ch.speed_mps) > 0.05:
            still = time.time()
        if "obstacles" in got:
            near = clearance(x, y, th, got["obstacles"].perception_obstacle)
            if near[0] == 0.0 and closest[0] > 0.0:
                print("%5.1fs CONTACT with obstacle %s at %.1f %.1f, ego at %.2f %.2f, %.2f m/s" % ((time.time() - t0,) + near[1:] + (x, y, ch.speed_mps)), flush=True)
            closest = min(closest, near)
        msg = ""
        if "plan" in got:
            d = got["plan"].debug.planning_data.scenario
            msg = "scenario %s stage %s" % (d.scenario_type, d.stage_type)
        if msg != last:
            print("%5.1fs x=%6.2f y=%6.2f %s" % (time.time() - t0, x, y, msg), flush=True)
            last = msg
        mx, my = x + 1.39 * math.cos(th), y + 1.39 * math.sin(th)       # middle of the car
        inside = abs(mx - s.x) < s.w / 2 and abs(my - s.y) < s.d / 2
        if time.time() - still > (4 if inside else 60):
            break
    want = math.pi if s.kind == "PARALLEL" else math.pi / 2 * s.up
    if s.kind != "PARALLEL" and math.cos(th - want) < 0:
        want += math.pi
    out = max(max(abs(cx - s.x) - s.w / 2, abs(cy - s.y) - s.d / 2) for cx, cy in corners(x, y, th))
    ok = inside and closest[0] > 0.0 and out < 0.05 and abs(wrap(th - want)) < math.radians(5)
    print("%s %s: %.0f s, %d gear changes, sideways %+.2f m, lengthways %+.2f m, heading error %.1f deg, over the line %.2f m, "
          "closest %.2f m (obstacle %s at %.1f %.1f)" % ((
        "PARKED" if ok else "NOT PARKED", stall, time.time() - t0, gears, mx - s.x, my - s.y,
        math.degrees(abs(wrap(th - want))), max(0.0, out)) + closest), flush=True)      # shutting cyber down can hang
    return 0 if ok else 1


if __name__ == "__main__":
    code = main()
    cyber.shutdown()
    sys.exit(code)
