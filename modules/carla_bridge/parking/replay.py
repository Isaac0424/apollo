#!/usr/bin/env python3
"""Looks at a recorded parking run: python replay.py <bag> <stall> [--film out.avi] [--start s] [--end s]

Prints what happened around the smallest gap to anything that moves, and draws the run from above:
blue the ego, yellow its planned path, red moving things with their predicted path, grey everything else.
"""
import argparse
import math
import sys

import cv2
import numpy as np

sys.path[:0] = ["/apollo", "/apollo/bazel-bin"]
from cyber.python.cyber_py3 import record
from modules.common_msgs.chassis_msgs import chassis_pb2
from modules.common_msgs.control_msgs import control_cmd_pb2
from modules.common_msgs.localization_msgs import localization_pb2
from modules.common_msgs.perception_msgs import perception_obstacle_pb2
from modules.common_msgs.planning_msgs import planning_pb2
from modules.common_msgs.prediction_msgs import prediction_obstacle_pb2

import lot
from park import box, gap

TYPES = {"/apollo/localization/pose": localization_pb2.LocalizationEstimate, "/apollo/canbus/chassis": chassis_pb2.Chassis,
         "/apollo/planning": planning_pb2.ADCTrajectory, "/apollo/control": control_cmd_pb2.ControlCommand,
         "/apollo/perception/obstacles": perception_obstacle_pb2.PerceptionObstacles,
         "/apollo/prediction": prediction_obstacle_pb2.PredictionObstacles}
PERSON = perception_obstacle_pb2.PerceptionObstacle.PEDESTRIAN


def frames(bag):
    """The latest message of every channel at each perception message."""
    now, t0 = {}, None
    for topic, data, _, t in record.RecordReader(bag).read_messages():
        if topic not in TYPES:
            continue
        m = TYPES[topic]()
        m.ParseFromString(data)
        t0 = t if t0 is None else t0
        now[topic.split("/")[2]] = m
        if topic == "/apollo/perception/obstacles" and len(now) == len(TYPES):
            yield (t - t0) / 1e9, dict(now)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("bag")
    p.add_argument("stall")
    p.add_argument("--film")
    p.add_argument("--start", type=float, default=0.0)
    p.add_argument("--end", type=float, default=1e9)
    a = p.parse_args()
    s, rows, movers, film = lot.BY_ID[a.stall], [], set(), None
    size, scale = (960, 720), 38.0
    px = lambda x, y: (int(size[0] / 2 + (x - s.x) * scale), int(size[1] / 2 - (y - s.y - s.up * 4.0) * scale))
    for t, m in frames(a.bag):
        q = m["localization"].pose
        x, y, th = q.position.x, q.position.y, q.heading
        me = box(x, y, th, 3.844, 1.058, 1.0)
        v = q.linear_velocity.x * math.cos(th) + q.linear_velocity.y * math.sin(th)
        near, plan, cmd = (99.0, None), m["planning"], m["control"]
        for o in m["perception"].perception_obstacle:
            if o.type == PERSON or math.hypot(o.velocity.x, o.velocity.y) > 0.3:
                movers.add(o.id)
            if o.id in movers:
                near = min(near, (gap(me, box(o.position.x, o.position.y, o.theta, o.length / 2, o.length / 2, o.width / 2)), o), key=lambda k: k[0])
        o, g = near[1], near[0]
        pred = next((k for k in m["prediction"].prediction_obstacle if o and k.perception_obstacle.id == o.id), None)
        ahead = [k for k in plan.trajectory_point if k.relative_time >= 0]
        rows.append(dict(t=t, x=x, y=y, th=th, v=v, gear=m["canbus"].gear_location, brake=cmd.brake, throttle=cmd.throttle, gap=g,
                         id=o.id if o else None, ox=o.position.x if o else 0, oy=o.position.y if o else 0,
                         ov=math.hypot(o.velocity.x, o.velocity.y) if o else 0, kind=o.type if o else 0,
                         paths=len(pred.trajectory) if pred else -1,
                         reach=max((math.hypot(k.path_point.x - o.position.x, k.path_point.y - o.position.y)
                                    for r in pred.trajectory for k in r.trajectory_point), default=0.0) if pred else 0.0,
                         stop=max((abs(k.v) for k in ahead), default=0.0) < 0.05, left=abs(ahead[-1].path_point.s - ahead[0].path_point.s) if ahead else 0,
                         vplan=ahead[0].v if ahead else 0.0, kind_plan=plan.trajectory_type))
        if a.film and a.start <= t <= a.end:
            im = np.full((size[1], size[0], 3), 245, np.uint8)
            fill = lambda pts, col, line=(60, 60, 60): (cv2.fillPoly(im, [np.array([px(*k) for k in pts])], col), cv2.polylines(im, [np.array([px(*k) for k in pts])], True, line, 1))
            cv2.polylines(im, [np.array([px(*k) for k in lot.polygon(s, 0.0)])], True, (0, 150, 0), 2)
            for k in m["perception"].perception_obstacle:
                if math.hypot(k.position.x - s.x, k.position.y - s.y) < 22:
                    fill(box(k.position.x, k.position.y, k.theta, k.length / 2, k.length / 2, k.width / 2), (60, 60, 230) if k.id in movers else (190, 190, 190))
            for k in m["prediction"].prediction_obstacle:
                if k.perception_obstacle.id in movers:
                    for r in k.trajectory:
                        cv2.polylines(im, [np.array([px(u.path_point.x, u.path_point.y) for u in r.trajectory_point])], False, (60, 60, 230), 1)
            fill(me, (0, 0, 200) if g == 0 else (200, 130, 40))
            cv2.line(im, px(x, y), px(x + 3.8 * math.cos(th), y + 3.8 * math.sin(th)), (255, 255, 255), 2)
            if ahead:
                cv2.polylines(im, [np.array([px(k.path_point.x, k.path_point.y) for k in ahead])], False, (0, 190, 240), 3)
            for i, txt in enumerate(("t %.1f s   ego %.2f m/s   gap %.2f m%s" % (t, v, g, "   CONTACT" if g == 0 else ""),
                                     "brake %.0f %%   plan: %s   mover %.2f m/s" % (cmd.brake, "STOP" if rows[-1]["stop"] else "drive", rows[-1]["ov"]))):
                cv2.putText(im, txt, (15, 30 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 200) if g == 0 else (30, 30, 30), 2)
            film = film or cv2.VideoWriter(a.film, cv2.VideoWriter_fourcc(*"MJPG"), 10, size)
            film.write(im)
    if film:
        film.release()
    if not rows:
        print("no complete frames")
        return
    hz = len(rows) / max(rows[-1]["t"] - rows[0]["t"], 1e-6)
    print("%d frames, %.1f s, %.1f per second, moving ids %s" % (len(rows), rows[-1]["t"], hz, sorted(movers)))
    first = next((i for i, r in enumerate(rows) if r["gap"] == 0), min(range(len(rows)), key=lambda i: rows[i]["gap"]))
    print("smallest gap %.2f m, first at %.1f s" % (rows[first]["gap"], rows[first]["t"]))
    print("    t  ego x     y  head     v gear brake thr | plan v  left stop type | id   x     y    v  paths reach   gap")
    step = max(1, int(hz / 4))
    for r in rows[max(0, first - int(7 * hz)):first + int(5 * hz):step]:
        print("%5.1f %6.2f %5.2f %5.1f %5.2f %4d %5.0f %3.0f | %6.2f %5.2f %4s %4d | %s %5.1f %5.2f %4.2f %3d %6.1f %6.2f" % (
            r["t"], r["x"], r["y"], math.degrees(r["th"]), r["v"], r["gear"], r["brake"], r["throttle"], r["vplan"], r["left"], "yes" if r["stop"] else "",
            r["kind_plan"], r["id"], r["ox"], r["oy"], r["ov"], r["paths"], r["reach"], r["gap"]))


if __name__ == "__main__":
    main()
