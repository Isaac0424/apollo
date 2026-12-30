#!/usr/bin/env python3
"""Derive the parking configuration from the normal one, so that the normal driving setup stays untouched.

python configure.py [bridge config dir] [CARLA host] [CARLA port]

  config/      bridge settings (same sensors, other town and spawn point), read through CARLA_BRIDGE_CONFIG_DIR
  conf/        planning and control configuration with parking values, and the dag files that use them
  Dreamview    mode "Carla Parking" (modules/dreamview/conf/hmi_modes/carla_parking.pb.txt)
Run it again after changing the normal configuration, the vehicle or the calibration table.
"""
import json
import os
import re
import sys

import yaml

import lot

HERE = os.path.dirname(os.path.abspath(__file__))
MODULES = "/apollo/modules"
CONF = HERE + "/conf"

# (setting, normal value, parking value), each must occur exactly once in planning_config.pb.txt
PLANNING = [
    # the default smoother of this version returns the raw, zigzagging hybrid A* path
    ("open_space_trajectory_optimizer_config {\n", "", "      trajectory_smoother: ITERATIVE_ANCHORING_SMOOTHER\n"),
    # coarser search: the first plan takes seconds instead of up to 25 s
    ("          step_size: ", "0.25", "0.5"),
    ("          grid_a_star_xy_resolution: ", "0.25", "0.5"),
    # The smoother, not the search, made the car wait (16 s of 16.5 s in one measured case): half as many path points,
    # and points that stay near the searched path, so that fewer rounds are needed to get rid of collisions.
    ("          interpolated_delta_s: ", "0.1", "0.2"),
    ("          default_bound: ", "2.0", "0.5"),
    # Measured: the car turns with 0.170 1/m at full steering. The search uses at most 0.131.
    ("            curvature_constraint: ", "0.18", "0.155"),
    # go all the way into the stall
    ("is_near_destination_threshold: ", "1", "0.25"),
    ("parking_depth_buffer: ", "0.2", "0.0"),
    # Keep 15 cm (half of this value) from every obstacle. Without it a plan may touch a car, and a few centimetres of
    # tracking error end the manoeuvre with "Found collision with obstacle".
    ("perception_obstacle_buffer: ", "0.0", "0.3"),
    ("longitudinal_offset_to_midpoint: ", "0.2", "0.3"),
    # parallel parking: stop in the middle of the gap (limited to half of the free length)
    ("  open_space_roi_decider_config {\n", "", "    parallel_park_end_x_buffer: 5.0\n"),
]
# A slow manoeuvre lags behind its time plan. By default that triggers a new search while the car keeps moving,
# and the result starts where the car was seconds ago: at 10 m this drove it into a pillar. The sideways limit stays.
PLANNING_FLAGS = ["--replan_longitudinal_distance_threshold=1000.0",
                  "--scenario_valet_parking_config_file=" + CONF + "/valet_parking_config.pb.txt"]
# Stop within centimetres: stronger speed and position control up to 2 m/s, the same in both directions.
CONTROL = [
    (r"(\n  low_speed_pid_conf \{[^}]*?kp: )0\.6\b", r"\g<1>2.0"),
    (r"(\n  station_pid_conf \{[^}]*?kp: )0\.2\b", r"\g<1>0.6"),
    (r"(reverse_station_pid_conf \{[^}]*?kp: )0\.2\b", r"\g<1>0.6"),
    (r"(reverse_speed_pid_conf \{[^}]*?kp: )0\.1\b", r"\g<1>2.0"),
    (r"(reverse_speed_pid_conf \{[^}]*?ki: )0\.05\b", r"\g<1>0.1"),
    (r"(reverse_speed_pid_conf \{[^}]*?kd: )0\.02\b", r"\g<1>0.0"),
    (r"(\n  station_error_limit: )2\.0\b", r"\g<1>0.5"),       # catch up gently, not at 1.4 m/s
]
# The smoothed parking path carries no curvature, so there is no feed-forward steering: look ahead along the path and
# steer harder on a sideways error. The lateral gain falls to the normal one (0.05) at 4.5 m/s, above the lot's speed.
CONTROL += [
    (r"(\n  matrix_q: )0\.05\b", r"\g<1>1.0"),
    (r"(\n  reverse_matrix_q: )0\.5\b", r"\g<1>1.0"),
    (r"(\n  reverse_matrix_q: )0\.4\b", r"\g<1>1.0"),
    (r"(  lat_err_gain_scheduler \{\n).*?(\n  \}\n)",
     r"\g<1>" + "\n".join("    scheduler {\n      speed: %s\n      ratio: %s\n    }" % v for v in (
         (2.0, 1.0), (3.0, 0.5), (4.5, 0.05), (8.0, 0.03), (12.0, 0.01), (20.0, 0.005), (25.0, 0.0025))) + r"\g<2>"),
    (r"(lat_controller_conf \{\n)", r"\g<1>  enable_look_ahead_back_control: true\n  lookahead_station: 1.4\n"
                                    r"  lookback_station: 1.4\n"),
]
CONTROL_EXTRA = "max_path_remain_when_stopped: 0.1\n"                    # 0.3 m short of the end otherwise


def read(path):
    with open(path) as f:
        return f.read()


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


def bridge(out, host, port):
    settings = yaml.safe_load(read(HERE + "/../config/settings.yaml"))
    c = settings["carla"]
    c["town"], c["report_gear"] = "OpenDriveMap", True                   # Apollo needs the gear to reverse
    if host:
        c["host"], c["port"] = host, int(port)
    write(out + "/settings.yaml", yaml.safe_dump(settings, default_flow_style=False))
    objects = json.loads(read(HERE + "/../config/objects.json"))
    for o in objects["objects"]:
        if o["id"] == "ego_vehicle":
            x, y, yaw = lot.EGO_START
            o["spawn_point"] = {"x": x, "y": y, "z": 0.3, "roll": 0.0, "pitch": 0.0, "yaw": yaw}
    write(out + "/objects.json", json.dumps(objects, indent=2))


def apollo():
    text = read(MODULES + "/planning/conf/planning_config.pb.txt")
    for key, old, new in PLANNING:
        assert text.count(key + old + ("\n" if old else "")) == 1, "planning_config.pb.txt changed: " + key
        text = text.replace(key + old, key + new)
    write(CONF + "/planning_config.pb.txt", text)
    write(CONF + "/planning.conf", read(MODULES + "/planning/conf/planning.conf") + "\n" + "\n".join(PLANNING_FLAGS) + "\n")

    # The parking stage may start with a stop on the spot. At 20 m that is outside Apollo's region of 15 m around the stall.
    text = read(MODULES + "/planning/conf/scenario/valet_parking_config.pb.txt")
    assert text.count("parking_spot_range_to_start: 20.0") == 1, "valet_parking_config.pb.txt changed"
    write(CONF + "/valet_parking_config.pb.txt", text.replace("range_to_start: 20.0", "range_to_start: 14.0")
          # Begin the manoeuvre 1 m instead of 5 m in front of the stall: about 4 m less to drive at walking speed.
          .replace("stop_type: PARKING\n", "stop_type: PARKING\n      stop_distance_to_target: 1.0\n"))

    text = read(MODULES + "/control/conf/control_conf.pb.txt")
    for pattern, new in CONTROL:
        text, n = re.subn(pattern, new, text, flags=re.S)
        assert n == 1, "control_conf.pb.txt changed: " + pattern
    assert "max_path_remain_when_stopped" not in text
    write(CONF + "/control_conf.pb.txt", CONTROL_EXTRA + text)
    write(CONF + "/control.conf", read(MODULES + "/control/conf/control.conf").replace(
        MODULES + "/control/conf/control_conf.pb.txt", CONF + "/control_conf.pb.txt"))

    dag = read(MODULES + "/planning/dag/planning.dag")
    write(CONF + "/parking_planning.dag", dag.replace(MODULES + "/planning/conf/", CONF + "/"))
    dag = read(MODULES + "/control/dag/control.dag")
    write(CONF + "/parking_control.dag", dag.replace(MODULES + "/control/conf/", CONF + "/"))

    mode = "# Generated by modules/carla_bridge/parking/configure.py\n"
    for name, path in (("Planning", CONF + "/parking_planning.dag"), ("Prediction", MODULES + "/prediction/dag/prediction.dag"),
                       ("Routing", MODULES + "/routing/dag/routing.dag"), ("Control", CONF + "/parking_control.dag")):
        mode += 'cyber_modules {\n  key: "%s"\n  value: {\n    dag_files: "%s"\n  }\n}\n' % (name, path)
    write(MODULES + "/dreamview/conf/hmi_modes/carla_parking.pb.txt", mode)


if __name__ == "__main__":
    args = sys.argv[1:] + [None] * 3
    bridge(args[0] or HERE + "/config", args[1], args[2])
    apollo()
    print("parking configuration written")
