#!/usr/bin/env python3
"""Write the Apollo HD map and the CARLA OpenDRIVE file of the parking lot.

Run inside the Apollo container: python make_map.py [output dir]
Then generate sim_map and routing_map (build_map.sh does both).
"""
import math
import os
import sys

sys.path[:0] = ["/apollo", "/apollo/bazel-bin"]
from google.protobuf import text_format
from modules.common_msgs.map_msgs import map_lane_pb2, map_pb2, map_road_pb2

import lot

L = map_lane_pb2.Lane
BT = map_lane_pb2.LaneBoundaryType
HERE = os.path.dirname(os.path.abspath(__file__))


def norm(a, b):
    n = math.hypot(b[0] - a[0], b[1] - a[1])
    return (b[0] - a[0]) / n, (b[1] - a[1]) / n


def length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def offset(pts, d):
    """Shift a polyline sideways, d > 0 to the left."""
    out = []
    for i, p in enumerate(pts):
        t = norm(pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)])
        out.append((p[0] - t[1] * d, p[1] + t[0] * d))
    return out


def straight(a, b, step=1.0):
    n = max(2, int(round(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def curve(p, h, q, g):
    """Quarter turn from p (heading h) to q (heading g)."""
    cross = h[0] * g[1] - h[1] * g[0]
    if abs(cross) < 1e-6:
        return straight(p, q)
    dx, dy = q[0] - p[0], q[1] - p[1]
    a, b = (dx * g[1] - dy * g[0]) / cross, (dy * h[0] - dx * h[1]) / cross   # p + a*h = q - b*g
    k = 0.5523
    c1 = (p[0] + h[0] * a * k, p[1] + h[1] * a * k)
    c2 = (q[0] - g[0] * b * k, q[1] - g[1] * b * k)
    n = 24
    out = []
    for i in range(n + 1):
        t = i / float(n)
        w = ((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3)
        out.append(tuple(w[0] * p[j] + w[1] * c1[j] + w[2] * c2[j] + w[3] * q[j] for j in (0, 1)))
    return out


def put_curve(c, pts):
    seg = c.segment.add()
    for x, y in pts:
        seg.line_segment.point.add(x=x, y=y, z=0.0)
    seg.s = 0.0
    seg.start_position.x, seg.start_position.y, seg.start_position.z = pts[0][0], pts[0][1], 0.0
    seg.heading = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
    seg.length = length(pts)


def add_lane(m, lid, pts, width, speed, left_type, right_type, road_left, road_right, turn=L.NO_TURN):
    l = m.lane.add()
    l.id.id = lid
    put_curve(l.central_curve, pts)
    l.length = length(pts)
    for b, d, t in ((l.left_boundary, width / 2, left_type), (l.right_boundary, -width / 2, right_type)):
        bp = offset(pts, d)
        put_curve(b.curve, bp)
        b.length = length(bp)
        b.virtual = False
        b.boundary_type.add(s=0.0).types.append(t)
    n = max(1, int(l.length))
    for i in range(n + 1):
        s = l.length * i / n
        l.left_sample.add(s=s, width=width / 2)
        l.right_sample.add(s=s, width=width / 2)
        l.left_road_sample.add(s=s, width=road_left)
        l.right_road_sample.add(s=s, width=road_right)
    l.speed_limit, l.type, l.turn, l.direction = speed, L.CITY_DRIVING, turn, L.FORWARD
    return l


def add_road(m, rid, lane_ids, left, right):
    r = m.road.add()
    r.id.id, r.type = rid, map_road_pb2.Road.PARK
    sec = r.section.add()
    sec.id.id = "1"
    for i in lane_ids:
        sec.lane_id.add(id=i)
    for pts, t in ((left, map_road_pb2.BoundaryEdge.LEFT_BOUNDARY), (right, map_road_pb2.BoundaryEdge.RIGHT_BOUNDARY)):
        e = sec.boundary.outer_polygon.edge.add()
        e.type = t
        put_curve(e.curve, pts)


def build():
    m = map_pb2.Map()
    m.header.version, m.header.date, m.header.vendor = b"1", b"2026-12-30", b"complex_parking"
    m.header.projection.proj = "+proj=utm +zone=31 +ellps=WGS84 +datum=WGS84 +units=m +no_defs"
    m.header.left, m.header.right, m.header.bottom, m.header.top = -48, 78, -14, 52
    lanes, ends, starts = {}, {}, {}
    for name, u, v, w, speed in lot.AISLES:
        a, b = lot.NODES[u], lot.NODES[v]
        h = norm(a, b)
        ta, tb = (0.0 if n == "ENT" else lot.TRIM for n in (u, v))
        a, b = (a[0] + h[0] * ta, a[1] + h[1] * ta), (b[0] - h[0] * tb, b[1] - h[1] * tb)
        # forward: from u to v (east or north), backward: from v to u
        fwd, bwd = name + "_f", name + "_b"
        mid = straight(a, b)
        for lid, pts, n_from, n_to in ((fwd, offset(mid, -w / 2), u, v), (bwd, offset(mid[::-1], -w / 2), v, u)):
            l = lanes[lid] = add_lane(m, lid, pts, w, speed, BT.DOTTED_YELLOW, BT.SOLID_WHITE, 1.5 * w + lot.MARGIN, 0.5 * w + lot.MARGIN)
            l.left_neighbor_reverse_lane_id.add(id=bwd if lid == fwd else fwd)
            starts.setdefault(n_from, []).append((lid, pts, w))
            ends.setdefault(n_to, []).append((lid, pts, w))
        add_road(m, "road_" + name, [fwd, bwd], offset(mid, w), offset(mid, -w))
    for node in lot.NODES:
        for i, p, wi in ends[node]:
            for o, q, wo in starts[node]:
                if i[:-2] == o[:-2]:
                    continue                      # no U-turns
                h, g = norm(p[-2], p[-1]), norm(q[0], q[1])
                cross = h[0] * g[1] - h[1] * g[0]
                turn = L.LEFT_TURN if cross > 0.5 else L.RIGHT_TURN if cross < -0.5 else L.NO_TURN
                lid, pts, w = "%s__%s" % (i, o), curve(p[-1], h, q[0], g), min(wi, wo)
                l = lanes[lid] = add_lane(m, lid, pts, w, 1.8, BT.DOTTED_WHITE, BT.DOTTED_WHITE, 1.5 * w, 0.5 * w, turn)
                l.predecessor_id.add(id=i)
                l.successor_id.add(id=o)
                lanes[i].successor_id.add(id=lid)
                lanes[o].predecessor_id.add(id=lid)
                add_road(m, "road_" + lid, [lid], offset(pts, w / 2), offset(pts, -w / 2))
    for s in lot.STALLS:
        p = m.parking_space.add()
        p.id.id, p.heading = s.id, math.pi / 2 * s.up if s.kind == "VERTICAL" else math.pi
        for x, y in lot.polygon(s, lot.MARGIN):
            p.polygon.point.add(x=x, y=y, z=0.0)
        lids = (s.aisle + "_f", s.aisle + "_b") if s.kind == "VERTICAL" else (s.aisle + "_b",)
        if s.id == lot.SCENARIOS["left"].stall:   # Apollo reroutes over the nearest linked lane, here the oncoming one
            lids = lids[:1]
        for lid in lids:
            pts = [(q.x, q.y) for q in lanes[lid].central_curve.segment[0].line_segment.point]
            along = abs(s.x - pts[0][0])
            o = m.overlap.add()
            o.id.id = "%s_%s" % (s.id, lid)
            a = o.object.add()
            a.id.id = lid
            a.lane_overlap_info.start_s = max(0.0, along - s.w / 2)
            a.lane_overlap_info.end_s = min(lanes[lid].length, along + s.w / 2)
            a.lane_overlap_info.is_merge = False
            b = o.object.add()
            b.id.id = s.id
            b.parking_space_overlap_info.SetInParent()
            p.overlap_id.add(id=o.id.id)
            lanes[lid].overlap_id.add(id=o.id.id)
    return m


def check(m):
    """Geometry the planner relies on. Raises on the first violation."""
    lanes = {l.id.id: [(p.x, p.y) for p in l.central_curve.segment[0].line_segment.point] for l in m.lane}
    assert len(lanes) == len(m.lane), "duplicate lane id"
    for l in m.lane:
        for x in l.successor_id:
            a, b = lanes[l.id.id], lanes[x.id]
            assert math.hypot(a[-1][0] - b[0][0], a[-1][1] - b[0][1]) < 1e-6, (l.id.id, x.id)
            h, g = norm(a[-2], a[-1]), norm(b[0], b[1])
            assert h[0] * g[0] + h[1] * g[1] > math.cos(math.radians(5)), ("kink", l.id.id, x.id)
        pts = lanes[l.id.id]
        for a, b, c in zip(pts, pts[1:], pts[2:]):
            h, g = norm(a, b), norm(b, c)
            ang = abs(math.atan2(h[0] * g[1] - h[1] * g[0], h[0] * g[0] + h[1] * g[1]))
            assert ang < 1e-6 or math.hypot(c[0] - a[0], c[1] - a[1]) / 2 / ang > 5.4, ("radius", l.id.id)
    boxes = [(s.id, s.x - s.w / 2, s.x + s.w / 2, s.y - s.d / 2, s.y + s.d / 2) for s in lot.STALLS]
    boxes += [("pillar%d" % i, p.x - .3, p.x + .3, p.y - .3, p.y + .3) for i, p in enumerate(lot.PILLARS)]
    for i, a in enumerate(boxes):
        for b in boxes[i + 1:]:
            assert min(a[2], b[2]) - max(a[1], b[1]) < 1e-3 or min(a[4], b[4]) - max(a[3], b[3]) < 1e-3, (a[0], b[0])
        for lid, pts in lanes.items():            # a car (half width 1.07 m) on any lane clears every stall
            for x, y in pts:
                d = math.hypot(max(a[1] - x, 0, x - a[2]), max(a[3] - y, 0, y - a[4]))
                assert d > 1.4, ("lane too close", lid, a[0], d)
    return len(lanes)


def xodr():
    """One flat shoulder road carries the whole lot, the aisles lie on it as driving lanes."""
    def road(rid, name, x, y, hdg, n, kind, w):
        side = lambda tag, i: ('<{t}><lane id="{i}" type="{k}" level="false"><link/>'
                               '<width sOffset="0" a="{w}" b="0" c="0" d="0"/>'
                               '<roadMark sOffset="0" type="solid" weight="standard" color="standard" width="0.12" laneChange="none"/>'
                               '</lane></{t}>').format(t=tag, i=i, k=kind, w=w)
        return ('<road name="{name}" length="{n}" id="{rid}" junction="-1"><link/>'
                '<type s="0" type="town"><speed max="15" unit="km/h"/></type>'
                '<planView><geometry s="0" x="{x}" y="{y}" hdg="{hdg}" length="{n}"><line/></geometry></planView>'
                '<elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile><lateralProfile/>'
                '<lanes><laneOffset s="0" a="0" b="0" c="0" d="0"/><laneSection s="0">{left}'
                '<center><lane id="0" type="none" level="false"><link/>'
                '<roadMark sOffset="0" type="broken" weight="standard" color="yellow" width="0.12" laneChange="none"/></lane></center>'
                '{right}</laneSection></lanes></road>').format(
                    name=name, n=n, rid=rid, x=x, y=y, hdg=hdg, left=side("left", 1), right=side("right", -1))
    roads = [road(1, "ground", -48, 19, 0, 126, "shoulder", 33)]
    for i, (name, u, v, w, _) in enumerate(lot.AISLES):
        a, b = lot.NODES[u], lot.NODES[v]
        h = norm(a, b)
        roads.append(road(10 + i, name, a[0], a[1], math.atan2(h[1], h[0]),
                          math.hypot(b[0] - a[0], b[1] - a[1]), "driving", w))
    return ('<?xml version="1.0" encoding="UTF-8"?><OpenDRIVE><header revMajor="1" revMinor="4" name="complex_parking" '
            'version="1" date="2026-12-30" north="52" south="-14" east="78" west="-48"/>' + "".join(roads) + "</OpenDRIVE>")


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "/apollo/modules/map/data/" + lot.MAP_NAME
    os.makedirs(out, exist_ok=True)
    m = build()
    n = check(m)
    with open(out + "/base_map.bin", "wb") as f:
        f.write(m.SerializeToString())
    with open(out + "/base_map.txt", "w") as f:
        f.write(text_format.MessageToString(m))
    with open(HERE + "/%s.xodr" % lot.MAP_NAME, "w") as f:
        f.write(xodr())
    print("%d lanes, %d parking spaces, %d parked cars, checks OK -> %s" % (n, len(m.parking_space), len(lot.parked_cars()), out))
