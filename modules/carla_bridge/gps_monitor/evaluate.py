"""Replays recorded runs (csv: time, speed, steering %, gear, x, y, heading, yaw rate) with a synthetic GPS.

The truth is used only to make the GPS signal and to score the result.
  python evaluate.py <folder with csv files> [--seeds 6]
"""
import argparse, glob, math, os
import numpy as np
from detector import GpsMonitor, Config, NORMAL, FAULT, LOST, SUSPECT, INIT

STEP = 0.05
FAULTS = {"정상": None, "점프 0.5m": ("jump", .5), "점프 1m": ("jump", 1.), "점프 3m": ("jump", 3.), "드리프트 0.05m/s": ("drift", .05),
          "드리프트 0.1m/s": ("drift", .1), "드리프트 0.3m/s": ("drift", .3), "드리프트 1m/s": ("drift", 1.), "좌표 멈춤": ("freeze", 0),
          "신호 끊김": ("drop", 0), "잡음 10배": ("noise", 10.)}


def load(path):
    d = np.loadtxt(path, delimiter=",")
    return d[:, 1] * np.where(d[:, 3] == 2, -1, 1), d[:, 2], d[:, 4:7]


def city(seed, speed=13.9, seconds=150):
    """50 km/h driving with stops and turns; speed sensor and steering have errors the monitor does not know."""
    r, c = np.random.default_rng(seed), Config()
    n = int(seconds / STEP); v = np.zeros(n); k = np.zeros(n); target = speed; kt = 0.
    for i in range(1, n):
        if i % 300 == 0: target = r.choice([speed, speed, speed * .5, 0.])
        if i % 100 == 0: kt = r.choice([0, 0, r.normal(0, .004), r.choice([-1, 1]) * .05 if v[i-1] < 6 else 0])
        v[i] = v[i-1] + np.clip(target - v[i-1], -2.5 * STEP, 1.5 * STEP); k[i] = k[i-1] + np.clip(kt - k[i-1], -.03 * STEP, .03 * STEP)
    p = np.zeros((n, 3))
    for i in range(1, n):
        h = p[i-1, 2] + v[i] * k[i] * STEP / 2
        p[i] = p[i-1] + [v[i] * STEP * math.cos(h), v[i] * STEP * math.sin(h), v[i] * k[i] * STEP]
    kerr = r.normal(0, .0003) + np.convolve(r.normal(0, 1, n), np.ones(40) / 40, "same") * .003
    steer = np.degrees(np.arctan((k + kerr) * c.wheel_base / c.curvature_gain)) / math.degrees(c.max_wheel_angle) * 100
    return v * (1 + r.normal(0, .008)), steer, p


def run(data, fault, sigma, seed, imu=False):
    v, steer, p = data; r = np.random.default_rng(seed); c = Config(gps_sigma=sigma); m = GpsMonitor(c)
    n, out = len(v), dict(false=0, det=None, err=None, early=False, armed=0., lost=None)
    moving = np.cumsum(np.abs(v)) * STEP
    # start after the monitor is ready and while the car still has some way to go
    lo, hi = np.searchsorted(moving, max(8., 40 * sigma)), np.searchsorted(moving, moving[-1] * .7)
    start = int(r.integers(lo, max(hi, lo + 1))) if fault else n + 1
    yaw = np.r_[0, np.diff(np.unwrap(p[:, 2]))] / STEP + r.normal(0, .0015) + r.normal(0, .003, n)     # IMU with bias and noise
    a = r.uniform(0, 2 * math.pi); u = np.array([math.cos(a), math.sin(a)]); frozen = None; kind, size = fault or (None, 0)
    for i in range(n):
        t = i * STEP; m.move(t, v[i], steer[i], dt=STEP, yaw_rate=yaw[i] if imu else None)
        if i % 2 == 0:
            z = p[i, :2] + c.antenna_x * np.array([math.cos(p[i, 2]), math.sin(p[i, 2])]) + r.normal(0, sigma, 2)
            if i >= start:
                if kind == "jump": z = z + size * u
                elif kind == "drift": z = z + size * (i - start) * STEP * u
                elif kind == "freeze": frozen = z if frozen is None else frozen; z = frozen
                elif kind == "noise": z = z + r.normal(0, sigma * size, 2)
            if not (kind == "drop" and i >= start): m.gps(t, *z)
        bad = m.state in (FAULT, LOST)
        if i < start:
            if m.state != INIT: out["armed"] += STEP
            if bad and not out["false"]: out["false"] = 1; out["ft"] = t; out["why"] = m.reason; break
        elif bad and out["det"] is None:
            out["det"] = (i - start) * STEP; out["derr"] = size * out["det"] if kind == "drift" else size
        if i == start and m.state == INIT: return None
        if out["det"] is not None and (i - start) * STEP <= out["det"] + 10:
            out["err"] = float(np.hypot(m.pose[0] - p[i, 0], m.pose[1] - p[i, 1]))
        elif out["det"] is not None: break
        if i >= start and out["det"] is None: out["miss"] = max(out.get("miss", 0.), float(np.hypot(m.pose[0] - p[i, 0], m.pose[1] - p[i, 1]))); out["left"] = (n - start) * STEP
    return out


def report(name, sets, sigma, seeds, imu=False):
    print(f"\n### {name}, GPS 표준편차 {sigma} m, {"IMU 회전속도" if imu else "조향각"} 사용\n{'상황':<18}{'시험':>5}{'감지':>7}{'지연 중앙/최대 s':>18}{'그때 오차 m':>12}{'10초 뒤 자체위치 오차 중앙/최대':>26}")
    for label, f in FAULTS.items():
        rs = [x for x in (run(d, f, sigma, 1000 * j + s, imu) for j, d in enumerate(sets) for s in range(seeds)) if x]
        false = [x for x in rs if x["false"]]; ok = [x for x in rs if not x["false"]]
        if f is None:
            print(f"{label:<18}{len(rs):>5}  오경보 {len(false)}회 / 감시 {sum(x['armed'] for x in rs)/60:.0f}분", [(round(x['ft']), x['why']) for x in false][:4]); continue
        miss = [x for x in ok if x["det"] is None]
        d = [x["det"] for x in ok if x["det"] is not None]; e = [x["err"] for x in ok if x["err"] is not None]; g = [x["derr"] for x in ok if x["det"] is not None]
        print(f"{label:<18}{len(ok):>5}{len(d):>5}개" + (f"{np.median(d):>12.1f} / {max(d):.1f}{(np.median(g) if f[0] in ("jump", "drift") else float("nan")):>12.2f}{np.median(e):>16.2f} / {max(e):.2f}" if d else "") + (f"  미감지 때 남은 시간 {[round(x['left']) for x in miss]} s, 위치 오차 {max(x['miss'] for x in miss):.1f} m" if miss else "") + (f"  (사전 오경보 {len(false)})" if false else ""))


if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("folder"); a.add_argument("--seeds", type=int, default=6); a.add_argument("--sigma", type=float, default=.05); a.add_argument("--city", action="store_true"); a.add_argument("--imu", action="store_true"); a = a.parse_args()
    if a.city: report("합성 시내주행 (최고 50km/h)", [city(s) for s in range(8)], a.sigma, max(1, a.seeds // 2), a.imu)
    else: report("CARLA 실제 기록 10개 (주차장, 최고 11km/h)", [load(f) for f in sorted(glob.glob(os.path.join(a.folder, "*.csv")))], a.sigma, a.seeds, a.imu)
