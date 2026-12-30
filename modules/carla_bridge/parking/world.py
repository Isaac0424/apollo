#!/usr/bin/env python3
"""Build the parking lot in a running CARLA, or play the moving actors of a scenario.

  python world.py build                 load the lot (stop the bridge first)
  python world.py play dynamic          pedestrians and a car backing out, waits for the ego
  python world.py photo out.png [view]  picture of the lot; views: top, aisle_a, aisle_b, aisle_c, ego
Options: --port 2000
"""
import argparse
import math
import os
import time

import carla

import lot
import traffic

HERE = os.path.dirname(os.path.abspath(__file__))
CUBE = "/Engine/BasicShapes/Cube.Cube"
WHITE, YELLOW, BLUE = carla.Color(45, 45, 45), carla.Color(50, 35, 0), carla.Color(0, 40, 160)


def loc(x, y, z=0.0):
    return carla.Location(x=x, y=-y, z=z)


def pose(x, y, yaw=0.0, z=0.0):
    return carla.Transform(loc(x, y, z), carla.Rotation(yaw=-yaw))


def draw_lines(world):
    d = world.debug
    todo = {}

    def line(a, b, c=WHITE):
        key = tuple(sorted((round(p[0], 2), round(p[1], 2)) for p in (a, b)))
        if c is not WHITE or key not in todo:     # neighbours share a line, the target colour wins
            todo[key] = c

    targets = {s.stall for s in lot.SCENARIOS.values()}
    for s in lot.STALLS:
        p = lot.polygon(s)
        lt, rt, rd, ld = (p[3], p[0], p[1], p[2]) if s.kind == "PARALLEL" else p
        color = BLUE if s.id in targets else WHITE
        for a, b in ((lt, ld), (ld, rd), (rd, rt)) + (((rt, lt),) if s.kind == "PARALLEL" else ()):
            line(a, b, color)
    for name, u, v, w, _ in lot.AISLES:           # dashed centre lines
        a, b = lot.NODES[u], lot.NODES[v]
        n = math.hypot(b[0] - a[0], b[1] - a[1])
        h = ((b[0] - a[0]) / n, (b[1] - a[1]) / n)
        s = 5.0
        while s < n - 5:
            line((a[0] + h[0] * s, a[1] + h[1] * s), (a[0] + h[0] * (s + 1.5), a[1] + h[1] * (s + 1.5)), YELLOW)
            s += 4.0
    for i, ((a, b), c) in enumerate(todo.items()):
        d.draw_line(loc(a[0], a[1], 0.04), loc(b[0], b[1], 0.04), 0.1, c, -1.0)
        if i % 20 == 19:                          # CARLA drops lines that arrive all at once
            time.sleep(0.1)


def build(client):
    with open(HERE + "/%s.xodr" % lot.MAP_NAME) as f:
        data = f.read()
    world = client.generate_opendrive_world(data, carla.OpendriveGenerationParameters(
        vertex_distance=2.0, max_road_length=200.0, wall_height=0.0, additional_width=0.0,
        smooth_junctions=False, enable_mesh_visibility=True))
    time.sleep(2)
    world = client.get_world()
    world.set_weather(carla.WeatherParameters.ClearNoon)
    bl = world.get_blueprint_library()
    failed, cars = [], 0
    for c in lot.parked_cars():
        bp = bl.find(c.model)
        bp.set_attribute("role_name", "parked")
        a = world.try_spawn_actor(bp, pose(c.x, c.y, c.yaw, 0.3))
        if a is None:
            failed.append(c)
            continue
        cars += 1
        a.set_simulate_physics(False)
        a.set_transform(pose(c.x, c.y, c.yaw, 0.02))
    n = 0
    for p in lot.props():
        if p.kind == "pillar":
            bp = bl.find("static.prop.mesh")
            bp.set_attribute("mesh_path", CUBE)
            bp.set_attribute("scale", str(lot.PILLAR))
            zs = [lot.PILLAR * (k + 0.5) for k in range(4)]
        else:
            bp, zs = bl.find("static.prop." + p.kind), [0.02]
        for z in zs:
            a = world.try_spawn_actor(bp, pose(p.x, p.y, p.yaw, z))
            n += a is not None
            if a is None:
                failed.append(p)
    draw_lines(world)
    time.sleep(1)
    print("map %s: %d parked cars, %d props, %d failed %s" % (world.get_map().name, cars, n, len(failed), failed[:5]))
    return not failed


def find_ego(world):
    for a in world.get_actors().filter("vehicle.*"):
        if a.attributes.get("role_name") == "ego_vehicle":
            return a
    return None


def state(a):
    t = a.get_transform()
    return t.location.x, -t.location.y, -math.radians(t.rotation.yaw)


class LeavingCar(object):
    """Backs out of its stall into the ego's lane, then leaves west on its own lane."""

    def __init__(self, world):
        s = lot.BY_ID[lot.LEAVING_CAR_STALL]
        bp = world.get_blueprint_library().find("vehicle.seat.leon")
        bp.set_attribute("role_name", "leaving_car")
        self.car, self.phase = world.spawn_actor(bp, pose(s.x, s.y, 90, 0.3)), 0

    def step(self, ego_x):
        x, y, th = state(self.car)
        v = self.car.get_velocity()
        v = math.hypot(v.x, v.y)
        ctl = carla.VehicleControl()
        speed = 0.0
        if self.phase == 0 and ego_x > 1.0:
            self.phase = 1
        if self.phase == 1:                       # straight back, then swing the tail east
            ctl.reverse, speed = True, 1.4
            ctl.steer = 1.0 if y < 4.2 else 0.0
            if math.cos(th) < -0.94:
                self.phase = 2
        elif self.phase == 2:                     # change gear
            if v < 0.1:
                self.phase = 3
        elif self.phase == 3 and x > -36:         # pure pursuit on y = 1.75, westbound
            speed = 2.5
            a = math.atan2(1.75 - y, -5.0) - th
            a = math.atan2(math.sin(a), math.cos(a))
            ctl.steer = max(-1.0, min(1.0, -math.atan(2 * 2.6 * math.sin(a) / 5.0) / 1.0))
        if speed > 0:
            e = speed - v
            ctl.throttle, ctl.brake = max(0.0, min(0.6, 0.25 + 0.4 * e)) if e > -0.2 else 0.0, 0.3 if e < -0.6 else 0.0
        else:
            ctl.brake = 1.0
        self.car.apply_control(ctl)

    def destroy(self):
        self.car.destroy()


class Walker(object):
    """Crosses the aisle once when the ego is 14 m away."""

    def __init__(self, world, x, side):
        bp = world.get_blueprint_library().filter("walker.pedestrian.*")[3 if side > 0 else 7]
        self.x, self.side = x, side
        self.w = world.spawn_actor(bp, pose(x, 3.2 * side, -90 * side, 1.0))

    def step(self, ego_x):
        _, y, _ = state(self.w)
        go = ego_x > self.x - 14.0 and y * self.side > -3.2
        self.w.apply_control(carla.WalkerControl(carla.Vector3D(0, float(self.side), 0), 1.3 if go else 0.0))

    def destroy(self):
        self.w.destroy()


class ScriptedCar(object):
    """Follows a path of traffic.py once the ego is close, and waits while the ego is in its way."""

    def __init__(self, world, path, reverse, trigger, speed):
        self.path, self.reverse, self.trigger, self.speed = path, reverse, trigger, speed
        self.i, self.go, self.done = 0, False, False
        x, y, th = traffic.start_pose(path, reverse)
        bp = world.get_blueprint_library().find("vehicle.seat.leon")
        bp.set_attribute("role_name", "scripted_car")
        self.car = world.spawn_actor(bp, pose(x + 1.3 * math.cos(th), y + 1.3 * math.sin(th), math.degrees(th), 0.3))

    def step(self, ego):
        ex, ey, eth = state(ego)
        x, y, th = state(self.car)
        if not self.go and self.trigger(ex):
            self.go = True
            print("scripted car starts, ego at %.1f %.1f" % (ex, ey), flush=True)
        v = self.car.get_velocity()
        v = math.hypot(v.x, v.y)
        ctl = carla.VehicleControl(reverse=self.reverse, brake=1.0)
        if self.go and not self.done:
            d, self.i, left = traffic.follow(self.path, self.reverse, x - 1.3 * math.cos(th), y - 1.3 * math.sin(th), th, self.i)
            self.done = left < 0.15
            h = th + (math.pi if self.reverse else 0.0)
            blocked = any(0 < u * math.cos(h) + w * math.sin(h) < 9.0 and abs(-u * math.sin(h) + w * math.cos(h)) < 2.3
                          for f in (-2.5, 0.0, 2.5) for u, w in ((ex + f * math.cos(eth) - x, ey + f * math.sin(eth) - y),))
            if not self.done and not blocked:
                e = min(self.speed, 0.4 + 0.6 * left) - v
                ctl.steer = max(-1.0, min(1.0, -d / traffic.MAX_STEER))
                ctl.throttle, ctl.brake = (max(0.0, min(0.6, 0.25 + 0.4 * e)), 0.0) if e > -0.2 else (0.0, 0.3)
        self.car.apply_control(ctl)

    def destroy(self):
        self.car.destroy()


class StallWalker(object):
    """Walks along way points near a stall: crosser starts when the ego reverses, loader 6 s after it has stopped."""

    def __init__(self, world, stall, kind):
        s = lot.BY_ID[stall]
        mouth = s.y + s.up * (s.d / 2 + 0.9)      # a line just in front of the parked cars
        across = s.y + s.up * (s.d / 2 + 6.0)
        self.kind, self.stall, self.since, self.go = kind, s, None, False
        if kind == "crosser":                     # comes out between two cars, passes the stall, crosses the aisle
            start = (s.x + 1.5 * s.w, s.y)
            self.way = [(start[0], mouth), (s.x - 1.5 * s.w, mouth), (s.x - 2.5 * s.w, across), (s.x - 9 * s.w, across)]
        else:
            start = (s.x, s.y + s.up * 0.5)
            self.way = [(s.x, mouth), (s.x + 1.5 * s.w, mouth), (s.x + 1.5 * s.w, s.y)]   # away from the car, between two others
        bp = world.get_blueprint_library().filter("walker.pedestrian.*")[5]
        self.start, self.first, self.blocked = start, self.way[0], None
        self.w = world.spawn_actor(bp, pose(start[0], start[1], 90 * s.up, 1.0))
        self.world = world

    def step(self, ego):
        x, y, _ = state(self.w)
        v = ego.get_velocity()
        v, now = math.hypot(v.x, v.y), self.world.get_snapshot().timestamp.elapsed_seconds
        ex, ey, _ = state(ego)
        if not self.go:
            if self.kind == "crosser":
                self.go = ego.get_control().reverse and v > 0.3 and abs(ex - self.stall.x) < 8
            elif v < 0.05 and math.hypot(ex - self.stall.x, ey - self.stall.y) < 14:
                self.since = now if self.since is None else self.since
                self.go = now - self.since > 6.0
            else:
                self.since = None
            if self.go:
                print("%s starts to walk, ego at %.1f %.1f" % (self.kind, ex, ey), flush=True)
        c = carla.WalkerControl(carla.Vector3D(0, 1, 0), 0.0)
        if self.go and self.way:
            dx, dy = self.way[0][0] - x, self.way[0][1] - y
            n = math.hypot(dx, dy)
            fx, fy = (dx / n, dy / n) if n > 0.01 else (0, 0)
            body = [(ex + f * math.cos(state(ego)[2]), ey + f * math.sin(state(ego)[2])) for f in (-1.9, -0.6, 0.6, 1.9)]
            if n < 0.25:
                self.way.pop(0)
            elif v < 0.1 and any(0 < (u - x) * fx + (w - y) * fy < 2.2 and abs((w - y) * fx - (u - x) * fy) < 1.4 for u, w in body):
                now = self.world.get_snapshot().timestamp.elapsed_seconds
                self.blocked = self.blocked or now        # nobody walks into a car that stands: wait, then turn back
                if now - self.blocked > 4.0 and self.kind == "crosser":
                    self.way = [self.first, self.start]
            else:
                c = carla.WalkerControl(carla.Vector3D(dx / n, -dy / n, 0), 1.2)
        self.w.apply_control(c)

    def destroy(self):
        self.w.destroy()


def play(client, name):
    world = client.get_world()
    actors = []
    try:
        if "leaving_car" in lot.SCENARIOS[name].actors:
            actors.append(LeavingCar(world))
        if "walkers" in lot.SCENARIOS[name].actors:
            actors += [Walker(world, lot.WALKER_X[0], 1), Walker(world, lot.WALKER_X[1], -1)]
        stall = lot.BY_ID[lot.SCENARIOS[name].stall]
        if "oncoming_car" in lot.SCENARIOS[name].actors:
            actors.append(ScriptedCar(world, *traffic.oncoming_path(), lambda ex: ex > stall.x - 9.0, 2.0))
        if "parking_car" in lot.SCENARIOS[name].actors:
            actors.append(ScriptedCar(world, *traffic.parking_path("A_S10"), lambda ex: ex > 8.0, 1.0))
        for kind in ("crosser", "loader"):
            if kind in lot.SCENARIOS[name].actors:
                actors.append(StallWalker(world, lot.SCENARIOS[name].stall, kind))
        if not actors:
            print("scenario %s has no moving actors" % name)
            return
        print("playing, Ctrl+C stops")
        while True:
            world.wait_for_tick(20.0)
            ego = find_ego(world)
            if ego is not None:
                x = state(ego)[0]
                for a in actors:
                    a.step(ego if isinstance(a, (StallWalker, ScriptedCar)) else x)
    except KeyboardInterrupt:
        pass
    finally:
        for a in actors:
            a.destroy()


VIEWS = {"top": (33, 19, 62, 90, -90), "aisle_a": (-4, -1, 7, 0, -20), "aisle_b": (14, 20, 6, 0, -22),
         "aisle_c": (58, 40, 6, 180, -22)}


def photo(client, path, view):
    world = client.get_world()
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", "1280")
    bp.set_attribute("image_size_y", "800")
    if view == "ego":
        x, y, th = state(find_ego(world))
        x, y, z, yaw, pitch = x, y, 24, 90, -90
    else:
        x, y, z, yaw, pitch = VIEWS[view]
    cam = world.spawn_actor(bp, carla.Transform(loc(x, y, z), carla.Rotation(yaw=-yaw, pitch=pitch)))
    got = []
    cam.listen(got.append)
    t = time.time()
    while len(got) < 8 and time.time() - t < 15:
        time.sleep(0.1)
    cam.stop()
    got[-1].save_to_disk(path)
    cam.destroy()
    print("saved", path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["build", "play", "photo"])
    ap.add_argument("args", nargs="*")
    ap.add_argument("--port", type=int, default=2000)
    a = ap.parse_args()
    cl = carla.Client("127.0.0.1", a.port)
    cl.set_timeout(60)
    if a.cmd == "build":
        raise SystemExit(0 if build(cl) else 1)
    elif a.cmd == "play":
        play(cl, a.args[0])
    else:
        photo(cl, a.args[0], a.args[1] if len(a.args) > 1 else "top")
