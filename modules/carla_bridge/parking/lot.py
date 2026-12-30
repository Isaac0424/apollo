"""Layout of the parking lot: the single source for the CARLA world and the Apollo HD map.

Coordinates are Apollo map coordinates (metres, x east, y north). CARLA uses y = -y.

      W2 ======= aisle C (6.0 m, narrow) ======= E2     north side: parallel stalls
      ||   row C_S                                ||
      ||   row B_N (pillars)                      ||
      W1 ======= aisle B (7.0 m) =============== E1
      ||   row B_S (pillars)                      ||
      ||   row A_N                                ||
ENT ==W0 ======= aisle A (7.0 m) =============== E0
           row A_S
All aisles are two-way.
"""
import collections
import random

MAP_NAME = "complex_parking"
TRIM = 8.0            # lanes stop this far from the centre of an intersection
EGO_START = (-34.0, -1.75, 0.0)

NODES = {"ENT": (-40.0, 0.0), "W0": (0.0, 0.0), "W1": (0.0, 20.0), "W2": (0.0, 40.0),
         "E0": (66.0, 0.0), "E1": (66.0, 20.0), "E2": (66.0, 40.0)}
# name, from, to, lane width, speed limit (m/s)
AISLES = [("IN", "ENT", "W0", 3.5, 4.0),
          ("A", "W0", "E0", 3.5, 3.0), ("B", "W1", "E1", 3.5, 3.0), ("C", "W2", "E2", 3.0, 2.5),
          ("W01", "W0", "W1", 3.5, 3.0), ("W12", "W1", "W2", 3.5, 3.0),
          ("E01", "E0", "E1", 3.5, 3.0), ("E12", "E1", "E2", 3.5, 3.0)]

# x, y: centre. w: along the aisle. d: away from it. up: +1 if the stall opens to the north.
Stall = collections.namedtuple("Stall", "id kind aisle x y w d up")
Prop = collections.namedtuple("Prop", "kind x y yaw")      # yaw in degrees, counter-clockwise
Car = collections.namedtuple("Car", "model x y yaw")

PILLAR = 0.6


def _build_stalls():
    stalls, pillars = [], []

    def row(name, aisle, y, up, w, n, d=5.5, kind="VERTICAL", x=9.0, group=0):
        for i in range(n):
            stalls.append(Stall("%s%02d" % (name, i + 1), kind, aisle, round(x + w / 2, 3), y, w, d, up))
            x += w
            if group and (i + 1) % group == 0 and i + 1 < n:
                pillars.append(Prop("pillar", round(x + PILLAR / 2, 3), y + up * (d / 2 - 1.0), 0.0))
                x += PILLAR

    row("A_S", "A", -6.25, 1, 2.8, 17)
    row("A_N", "A", 6.25, -1, 2.8, 17)
    row("B_S", "B", 13.75, 1, 2.6, 17, group=3)
    row("B_N", "B", 26.25, -1, 2.6, 17, group=3)
    row("C_S", "C", 34.25, 1, 2.6, 18)
    row("C_N", "C", 44.25, -1, 7.0, 7, d=2.5, kind="PARALLEL")
    return stalls, pillars


STALLS, PILLARS = _build_stalls()
BY_ID = {s.id: s for s in STALLS}

# target stall, first aisle in driving direction, what makes it hard, moving actors
Scenario = collections.namedtuple("Scenario", "stall direction note actors")
SCENARIOS = collections.OrderedDict([
    ("basic", Scenario("A_S10", "e", "reverse in between two parked cars", [])),
    ("left", Scenario("A_N11", "e", "stall on the left, across the oncoming lane, next to a long van", [])),
    ("pillar", Scenario("B_S10", "e", "2.6 m stall, pillar on one side, badly parked car on the other", [])),
    ("narrow", Scenario("C_S11", "e", "2.6 m stall on the 6 m aisle", [])),
    ("parallel", Scenario("C_N04", "w", "parallel parking, 7 m gap", [])),
    ("dynamic", Scenario("A_S13", "e", "pedestrians cross and a car backs out on the way", ["walkers", "leaving_car"])),
    ("pedestrian", Scenario("A_S10", "e", "someone walks behind the car while it reverses into the stall", ["crosser"])),
    ("loading", Scenario("A_S13", "e", "someone stands in the free stall and leaves after the car has stopped", ["loader"])),
    ("oncoming", Scenario("A_S10", "e", "a car comes the other way while the manoeuvre needs its lane", ["oncoming_car"])),
    ("parking_ahead", Scenario("A_S13", "e", "the car ahead blocks the aisle and reverses into a stall first", ["parking_car"])),
])
LEAVING_CAR_STALL = "A_N06"
WALKER_X = (17.0, 27.0)

# stalls that stay empty besides the scenario targets
EMPTY = {"A_S03", "A_N03", "B_S04", "B_N08", "B_N13", "C_S05", "C_S15", "C_N02", LEAVING_CAR_STALL}
CONED = "B_N05"       # closed stall
SMALL = ["vehicle.audi.a2", "vehicle.citroen.c3", "vehicle.mini.cooper_s", "vehicle.nissan.micra",
         "vehicle.seat.leon", "vehicle.toyota.prius", "vehicle.audi.tt", "vehicle.bmw.grandtourer",
         "vehicle.tesla.model3", "vehicle.mercedes.coupe"]


def parked_cars():
    """Deterministic: the same lot every time."""
    rng = random.Random(7)
    targets = {s.stall for s in SCENARIOS.values()}
    beside = {"%s%02d" % (t[:3], int(t[3:]) + k) for t in targets for k in (-1, 1)}
    cars = []
    for s in STALLS:
        if s.id in targets or s.id in EMPTY or s.id == CONED:
            continue
        if s.id not in beside and rng.random() < 0.22:
            continue
        model = rng.choice(SMALL)
        if s.kind == "PARALLEL":
            cars.append(Car(model, s.x + rng.uniform(-0.3, 0.3), s.y, 180.0))
            continue
        x, y = s.x + rng.uniform(-0.1, 0.1), s.y + rng.uniform(-0.2, 0.2)
        yaw = rng.choice((90.0, -90.0)) + rng.uniform(-2, 2)
        if s.id == "B_S11":                       # hugs the line towards the pillar scenario target
            model, x, yaw = "vehicle.audi.tt", s.x - 0.15, 91.0
        if s.id == "A_N12":                       # long van next to the "left" target
            model, x, y, yaw = "vehicle.mercedes.sprinter", s.x + 0.1, s.y + 0.1, 90.0
        cars.append(Car(model, x, y, yaw))
    return cars


def props():
    out = list(PILLARS)
    c = BY_ID[CONED]
    for dx in (-0.8, 0.0, 0.8):
        out.append(Prop("constructioncone", c.x + dx, c.y + c.up * 2.2, 0.0))
    # islands between the back-to-back rows
    for y in (10.0, 30.25):
        for i in range(9):
            out.append(Prop("plantpot04", 11.0 + 5.5 * i, y, 0.0))
    out.append(Prop("shoppingcart", 32.6, 10.0, 30.0))
    out.append(Prop("shoppingtrolley", 38.0, 30.25, 0.0))
    return out


PARALLEL_EXTRA = 0.6  # free space between a parallel stall's line and the neighbouring car, on both sides
MARGIN = 0.15         # Apollo treats the outline of a stall as a wall, but it is only paint


def polygon(s, margin=0.0):
    """Corner order that Apollo's OpenSpaceRoiDecider expects, seen with the opening upwards:
    vertical: left_top, right_top, right_down, left_down;  parallel: right_top, right_down, left_down, left_top.
    margin widens the stall and moves its opening away from the aisle (the parked cars are obstacles anyway)."""
    side = margin + (PARALLEL_EXTRA if margin and s.kind == "PARALLEL" else 0.0)
    deep = margin if s.kind == "PARALLEL" else 0.0             # kerb side
    hw, top, down = (s.w / 2 + side) * s.up, (s.d / 2 - margin) * s.up, (s.d / 2 + deep) * s.up
    lt, rt = (s.x - hw, s.y + top), (s.x + hw, s.y + top)
    rd, ld = (s.x + hw, s.y - down), (s.x - hw, s.y - down)
    return [rt, rd, ld, lt] if s.kind == "PARALLEL" else [lt, rt, rd, ld]
