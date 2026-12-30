#!/usr/bin/env python3
"""Watches the GPS while Apollo and the CARLA bridge run, see detector.py for the method.

  python3 monitor.py                              watch only
  python3 monitor.py --inject jump:3:60           pretend the GPS jumps 3 m after 60 s (also drift:0.3:60, freeze:0:60, drop:0:60)
  python3 monitor.py --act                        also ask Apollo to pull over (FAULT) or stop (LOST)

Reads GPS, IMU and chassis. Does not read /apollo/localization/pose, which is CARLA's true pose.
Writes /apollo/localization/msf_status: OK, WARNNING (one-off outlier or not ready yet) or ERROR.
"""
import argparse
import math
import os
import sys
import threading
import time

sys.path[:0] = ["/apollo", "/apollo/bazel-bin", os.path.dirname(os.path.abspath(__file__))]
from cyber.python.cyber_py3 import cyber
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from modules.common_msgs.localization_msgs.imu_pb2 import CorrectedImu
from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationStatus, MeasureState
from modules.common_msgs.planning_msgs.pad_msg_pb2 import PadMessage
from modules.common_msgs.sensor_msgs.gnss_best_pose_pb2 import GnssBestPose

from detector import FAULT, INIT, LOST, NORMAL, SUSPECT, Config, GpsMonitor

EARTH = 6378137.0
LEVEL = {NORMAL: MeasureState.OK, INIT: MeasureState.WARNNING, SUSPECT: MeasureState.WARNNING,
         FAULT: MeasureState.ERROR, LOST: MeasureState.ERROR}


class Node:
    def __init__(self, node, a):
        self.a, self.lock = a, threading.Lock()
        self.m = GpsMonitor(Config(gps_sigma=a.sigma))
        self.origin = self.yaw = self.began = self.frozen = self.shown = None
        self.kind, self.size, self.after = (a.inject.split(":") + ["0", "0"])[:3] if a.inject else (None, 0, 0)
        self.size, self.after = float(self.size), float(self.after)
        p = a.prefix
        self.status = node.create_writer(p + "/localization/msf_status", LocalizationStatus)
        self.pad = node.create_writer(p + "/planning/pad", PadMessage) if a.act else None
        node.create_reader(p + "/canbus/chassis", Chassis, self.on_chassis)
        node.create_reader(p + "/sensor/gnss/corrected_imu", CorrectedImu, self.on_imu)
        node.create_reader(p + "/sensor/gnss/best_pose", GnssBestPose, self.on_gps)

    def on_imu(self, msg):
        self.yaw = (msg.header.timestamp_sec, msg.imu.angular_velocity.z)

    def on_chassis(self, msg):
        t = msg.header.timestamp_sec
        speed = -msg.speed_mps if msg.gear_location == Chassis.GEAR_REVERSE else msg.speed_mps
        yaw = self.yaw[1] if self.yaw and abs(t - self.yaw[0]) < 0.3 else None
        with self.lock:
            self.m.move(t, speed, msg.steering_percentage, dt=self.a.step or None, yaw_rate=yaw)
            self.publish(t)

    def on_gps(self, msg):
        t = msg.header.timestamp_sec
        if self.origin is None:
            self.origin, self.began = (msg.latitude, msg.longitude), t
        x = math.radians(msg.longitude - self.origin[1]) * EARTH * math.cos(math.radians(self.origin[0]))
        y = math.radians(msg.latitude - self.origin[0]) * EARTH
        s = t - self.began - self.after
        if self.kind and s >= 0:
            if self.kind == "drop":
                return
            if self.kind == "freeze":
                x, y = self.frozen = self.frozen or (x, y)
            y += {"jump": self.size, "drift": self.size * s}.get(self.kind, 0.0)
        sigma = max(msg.latitude_std_dev, msg.longitude_std_dev)
        with self.lock:
            self.m.gps(t, x, y, sigma if sigma > 0 else None)

    def publish(self, t):
        m = self.m
        out = LocalizationStatus()
        out.header.timestamp_sec, out.header.module_name = time.time(), "gps_monitor"
        out.measurement_time, out.fusion_status = t, LEVEL[m.state]
        out.state_message = "GPS %s %s -> %s" % (m.state, m.reason, m.action)
        self.status.write(out)
        if m.state != self.shown:
            print("%8.2f  %-7s %-9s %s" % (t - (self.began or t), m.state, m.action, m.reason), flush=True)
            if self.pad and m.state in (FAULT, LOST):
                pad = PadMessage()
                pad.header.timestamp_sec, pad.header.module_name = time.time(), "gps_monitor"
                pad.action = PadMessage.PULL_OVER if m.state == FAULT else PadMessage.STOP
                self.pad.write(pad)
            self.shown = m.state


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--sigma", type=float, default=0.05, help="GPS standard deviation in m if the receiver reports none")
    p.add_argument("--step", type=float, default=0.05, help="CARLA's fixed step in s; 0 uses the time stamps (real car)")
    p.add_argument("--inject", help="kind:size:seconds, on the monitor's own copy of the GPS only")
    p.add_argument("--act", action="store_true")
    p.add_argument("--prefix", default="/apollo", help=argparse.SUPPRESS)
    args = p.parse_args()
    cyber.init()
    n = cyber.Node("gps_monitor_%d" % os.getpid())
    keep = Node(n, args)
    n.spin()
    cyber.shutdown()
