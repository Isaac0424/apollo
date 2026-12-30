"""Detects a GPS position that the car cannot physically have reached.

From where the car was n seconds ago, speed and steering (bicycle model) or yaw rate say where it can be now, with an
uncertainty that grows with distance and curvature. A GPS position outside that ellipse is not believed. The same
check runs over several n: a short one catches jumps, a long one catches slow drift, which stays inside the ellipse
from one frame to the next.

Only numpy, no Apollo or CARLA imports. It never sees the simulator's true pose.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

INIT, NORMAL, SUSPECT, FAULT, LOST = "INIT", "NORMAL", "SUSPECT", "FAULT", "LOST"


@dataclass
class Config:
    wheel_base: float = 2.87
    max_wheel_angle: float = 8.20304748437 / 16.0   # rad at 100 % steering
    curvature_gain: float = 0.87     # real / bicycle model curvature, measured on 10 recorded runs
    antenna_x: float = 2.4           # GPS antenna ahead of the rear axle, m
    gps_sigma: float = 0.05          # per axis, m; used when the receiver reports no standard deviation
    horizons: tuple = (1.0, 5.0, 15.0)
    gate: float = 27.6               # chi-square, 2 degrees of freedom: 1 in a million
    confirm_time: float = 0.5        # outside the ellipse this long: fault
    recover_time: float = 3.0        # back inside this long: healthy again
    timeout: float = 1.0             # no GPS for this long: fault
    lost_sigma: float = 0.5          # own position less certain than this (m): stop
    scale_sigma: float = 0.015       # speed error, fraction
    curv_sigma: float = 0.002        # constant curvature error, 1/m
    turn_noise: tuple = (0.0015, 0.15)   # heading error in rad per sqrt(m): going straight, plus this times curvature
    max_spread: float = 3.0          # a prediction less certain than this (m) proves nothing and is not used
    slip_sigma: float = 0.02         # m of position noise per sqrt(m) driven
    yaw_rate_sigma: float = 0.005    # heading error in rad per sqrt(s), when an IMU yaw rate is given


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class GpsMonitor:
    """States are rows of [x, y, heading, speed scale error, curvature error]. Row 0 follows the GPS, the others are
    copies of row 0 from the past that have since been moved by speed and steering alone."""

    def __init__(self, config=None):
        self.c = config or Config()
        self.reset()

    def reset(self):
        self.state, self.reason = INIT, "waiting for motion"
        self.X, self.P = np.zeros((0, 5)), np.zeros((0, 5, 5))
        self.born = []                       # time at which each row was copied
        self.t = self.last_gps = self.last_copy = None
        self.bad_since = self.good_since = None
        self.start = None                    # (gps x, gps y) when initialisation began
        self.local = np.zeros(3)             # pose since then
        self.error, self.ratio, self.horizon = 0.0, 0.0, 0.0
        self.recent = deque(maxlen=5)

    # ---------------------------------------------------------------- motion
    def move(self, t, speed, steering_pct, dt=None, yaw_rate=None):
        """speed in m/s, negative backwards. dt overrides the time stamps (CARLA: the fixed simulation step)."""
        if self.t is None:
            self.t = t
            return
        dt = t - self.t if dt is None else dt
        self.t = t
        if dt <= 0.0:
            return
        c, ds = self.c, speed * dt
        curv = c.curvature_gain * math.tan(steering_pct / 100.0 * c.max_wheel_angle) / c.wheel_base
        if yaw_rate is not None and abs(speed) > 0.3:
            curv = yaw_rate / speed
        if self.state == INIT:
            h = self.local[2] + ds * curv / 2.0
            self.local += [ds * math.cos(h), ds * math.sin(h), ds * curv]
            return
        X, P = self.X, self.P
        s, k = ds * (1.0 + X[:, 3]), curv + X[:, 4]
        h = X[:, 2] + s * k / 2.0
        cos, sin = np.cos(h), np.sin(h)
        X[:, 0] += s * cos
        X[:, 1] += s * sin
        X[:, 2] += s * k
        F = np.tile(np.eye(5), (len(X), 1, 1))
        F[:, 0, 2], F[:, 1, 2] = -s * sin, s * cos
        F[:, 0, 3], F[:, 1, 3], F[:, 2, 3] = ds * cos, ds * sin, ds * k
        F[:, 2, 4] = s
        a = abs(ds)
        turn = c.yaw_rate_sigma ** 2 * dt if yaw_rate is not None else (c.turn_noise[0] + c.turn_noise[1] * abs(curv)) ** 2 * a
        Q = np.diag([c.slip_sigma ** 2 * a, c.slip_sigma ** 2 * a, turn, 1e-7 * a, 1e-8 * a])
        self.P = F @ P @ F.transpose(0, 2, 1) + Q
        if self.state in (NORMAL, SUSPECT) and self.last_gps is not None and t - self.last_gps > c.timeout:
            self._fault("no GPS for %.1f s" % (t - self.last_gps), t)
        if self.state == FAULT and self.position_sigma > c.lost_sigma:
            self.state = LOST

    # ---------------------------------------------------------------- GPS
    def gps(self, t, x, y, sigma=None):
        """x, y of the antenna in m (east, north)."""
        sigma = sigma or self.c.gps_sigma
        z = np.array([x, y])
        self.last_gps = t
        if self.state == INIT:
            return self._initialise(t, z, sigma)
        err, chi2, H, S = self._compare(z, sigma)
        i = self._worst(t, chi2)
        self.error, self.ratio, self.horizon = float(np.hypot(*err[i])), float(chi2[i] / self.c.gate), t - self.born[i]
        outside = chi2[i] > self.c.gate
        if self.state in (FAULT, LOST):
            if self.state == LOST or outside:
                self.good_since = None
            else:
                self.good_since = self.good_since or t
                if t - self.good_since >= self.c.recover_time:
                    self.state, self.reason, self.bad_since = NORMAL, "GPS agrees again", None
        elif outside:
            self.bad_since = self.bad_since or t
            self.state = SUSPECT
            self.reason = "%.2f m outside prediction over %.0f s" % (self.error, self.horizon)
            if t - self.bad_since >= self.c.confirm_time:
                self._fault(self.reason, t, i)
        else:
            self.state, self.reason, self.bad_since = NORMAL, "", None
        if self.state == NORMAL:
            self._correct(err[0], H[0], S[0])
            if t - self.last_copy >= 1.0:
                self._copy(t)
        return self.state

    def _compare(self, z, sigma):
        a = self.c.antenna_x
        cos, sin = np.cos(self.X[:, 2]), np.sin(self.X[:, 2])
        err = z - self.X[:, :2] - a * np.c_[cos, sin]
        H = np.zeros((len(self.X), 2, 5))
        H[:, 0, 0] = H[:, 1, 1] = 1.0
        H[:, 0, 2], H[:, 1, 2] = -a * sin, a * cos
        S = H @ self.P @ H.transpose(0, 2, 1) + np.eye(2) * sigma ** 2
        return err, np.einsum("ni,nij,nj->n", err, np.linalg.inv(S), err), H, S

    def _worst(self, t, chi2):
        """Row with the largest violation among the rows closest to each horizon"""
        if self.state in (FAULT, LOST):
            return 0
        age, ok = t - np.array(self.born), self._spread() < self.c.max_spread
        rows = {0} | {int(np.argmin(np.where(ok, abs(age - h), np.inf))) for h in self.c.horizons if ok.any() and age.max() >= h - 0.5}
        return max(rows, key=lambda i: chi2[i])

    def _spread(self):
        return np.sqrt(self.P[:, 0, 0] + self.P[:, 1, 1])

    def _correct(self, err, H, S):
        K = self.P[0] @ H.T @ np.linalg.inv(S)
        self.X[0] += K @ err
        A = np.eye(5) - K @ H
        self.P[0] = A @ self.P[0]
        self.P[0] = (self.P[0] + self.P[0].T) / 2.0

    def _copy(self, t):
        keep = [0] + [i for i in range(1, len(self.X)) if t - self.born[i] <= max(self.c.horizons) + 0.5]
        self.X = np.vstack([self.X[keep], self.X[:1]])
        self.P = np.concatenate([self.P[keep], self.P[:1]])
        self.born = [t] + [self.born[i] for i in keep[1:]] + [t]
        self.last_copy = t

    def _fault(self, reason, t, row=None):
        """Go on from a copy made before the fault: the current estimate may already have followed the bad GPS."""
        if row in (None, 0):
            age = t - np.array(self.born)
            ok = self._spread() < self.c.max_spread
            old = [i for i in range(1, len(self.X)) if age[i] >= 1.0 and ok[i]]
            row = min(old, key=lambda i: age[i]) if old else 0
        self.X, self.P, self.born = self.X[row:row + 1].copy(), self.P[row:row + 1].copy(), [t]
        self.last_copy, self.good_since = t, None
        self.state, self.reason = FAULT, reason

    def _initialise(self, t, z, sigma):
        self.recent.append(z)
        if len(self.recent) < 5:
            return self.state
        mean = np.mean(self.recent, axis=0)
        if self.start is None:
            self.start, self.local = mean, np.zeros(3)
            return self.state
        a = self.c.antenna_x
        moved = self.local[:2] + a * np.array([math.cos(self.local[2]) - 1.0, math.sin(self.local[2])])
        dist = float(np.hypot(*moved))
        if dist < max(4.0, 30.0 * sigma):
            return self.state
        d = z - self.start
        if abs(np.hypot(*d) - dist) > 0.1 * dist + 5.0 * sigma:     # GPS and wheels disagree already
            self.start, self.reason = None, "GPS and wheel distance disagree"
            self.recent.clear()
            return self.state
        h = wrap(math.atan2(d[1], d[0]) - math.atan2(moved[1], moved[0]) + self.local[2])
        self.X = np.array([[z[0] - a * math.cos(h), z[1] - a * math.sin(h), h, 0.0, 0.0]])
        sh = 1.5 * sigma / dist + 0.02
        self.P = np.diag([sigma ** 2 + (a * sh) ** 2] * 2 + [sh ** 2, self.c.scale_sigma ** 2, self.c.curv_sigma ** 2])[None]
        self.born, self.last_copy = [t], t
        self.state, self.reason = NORMAL, ""
        self._copy(t)
        return self.state

    # ---------------------------------------------------------------- result
    @property
    def position_sigma(self):
        return math.sqrt(max(np.linalg.eigvalsh(self.P[0, :2, :2]))) if len(self.P) else float("inf")

    @property
    def pose(self):
        """x, y (rear axle) and heading to drive with; independent of the GPS while it is faulty"""
        return (float(self.X[0, 0]), float(self.X[0, 1]), wrap(float(self.X[0, 2]))) if len(self.X) else None

    @property
    def action(self):
        """What the car should do"""
        return {INIT: "WAIT", NORMAL: "DRIVE", SUSPECT: "DRIVE", FAULT: "SLOW_DOWN", LOST: "STOP"}[self.state]
