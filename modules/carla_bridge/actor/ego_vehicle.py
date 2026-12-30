#!/usr/bin/env python

#
# Copyright (c) 2018-2020 Intel Corporation
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
#
"""
Classes to handle Carla vehicles
"""
import math

import numpy as np
import carla
import yaml
from google.protobuf import text_format
from carla import VehicleControl, Location

from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate, LocalizationStatus
from modules.common_msgs.chassis_msgs.chassis_pb2 import Chassis
from modules.common_msgs.config_msgs.vehicle_config_pb2 import VehicleConfig
from modules.common_msgs.control_msgs.control_cmd_pb2 import ControlCommand
from modules.common_msgs.transform_msgs.transform_pb2 import TransformStamped, TransformStampeds

from carla_bridge.actor.vehicle import Vehicle
import carla_bridge.utils.transforms as trans


SETTINGS_FILE = "/apollo/modules/carla_bridge/config/settings.yaml"
VEHICLE_PARAM_FILE = "/apollo/modules/common/data/vehicle_param.pb.txt"


class EgoVehicle(Vehicle):
    """
    Vehicle implementation details for the ego vehicle
    """

    def __init__(self, uid, name, parent, node, carla_actor, world):
        """
        Constructor

        :param uid: unique identifier for this object
        :type uid: int
        :param name: name identiying this object
        :type name: string
        :param parent: the parent of this
        :param node: node-handle
        :type node: CompatibleNode
        :param carla_actor: carla actor object
        :type carla_actor: carla.Actor
        """
        super(EgoVehicle, self).__init__(uid=uid,
                                         name=name,
                                         parent=parent,
                                         node=node,
                                         carla_actor=carla_actor)
        self.world = world

        self.vehicle_info_writed = False
        self.vehicle_control_override = False
        self.vehicle_loc_set = False
        
        self._load_geometry()

        self.vehicle_chassis_writer = node.new_writer(
            "/apollo/canbus/chassis",
            Chassis,
            qos_depth=10)
        self.vehicle_pose_writer = node.new_writer(
            "/apollo/localization/pose",
            LocalizationEstimate,
            qos_depth=10)
        self.localization_status_writer = node.new_writer(
            "/apollo/localization/msf_status",
            LocalizationStatus,
            qos_depth=10)
        self.tf_writer = node.new_writer("/tf", TransformStampeds)

        self.control_reader = node.new_reader(
            "/apollo/control",
            ControlCommand,
            lambda data: self.control_command_updated(data, manual_override=False))

    def _load_geometry(self):
        """
        Steering range and rear axle position of the CARLA vehicle.

        100% steering is max_steer_angle / steer_ratio (about 29 deg at the wheel) for Apollo but
        max_steer_angle of the wheel (70 deg for the MKZ) for CARLA, and Apollo expects the
        localization pose at the rear axle while CARLA reports the vehicle center.
        """
        config = VehicleConfig()
        with open(VEHICLE_PARAM_FILE, encoding="utf-8") as f:
            text_format.Merge(f.read(), config, allow_unknown_field=True)
        param = config.vehicle_param
        self.apollo_max_wheel_deg = math.degrees(param.max_steer_angle / param.steer_ratio)

        physics = self.carla_actor.get_physics_control()
        self.carla_max_wheel_deg = max(w.max_steer_angle for w in physics.wheels)
        self.steering_curve = [(p.x, p.y) for p in physics.steering_curve]
        # Smooth drivetrain. By default CARLA brakes at 3 m/s2 as soon as the throttle is released and jumps
        # to 14 m/s2 when it shifts gears, too short for any controller to catch. Two alternatives, chosen by
        # "drivetrain" in config/settings.yaml. Each has its own pedal table, so always switch with
        # Carla-Apollo/scripts/set_drivetrain.sh:
        #   6speed: the original gears, but with little engine inertia and no torque gap while shifting
        #   single: one fixed gear (total ratio 7, good for about 110 km/h), like an electric car
        with open(SETTINGS_FILE, encoding="utf-8") as f:
            drivetrain = yaml.safe_load(f)["carla"]["ego_vehicle"].get("drivetrain", "single")
        physics.damping_rate_zero_throttle_clutch_engaged = physics.damping_rate_full_throttle
        if drivetrain == "6speed":
            physics.moi = 0.05
            physics.clutch_strength = 3.0
            physics.gear_switch_time = 0.0
        else:
            physics.moi = 0.2
            gears = physics.forward_gears
            for gear in gears:
                gear.ratio = 7.0 / physics.final_ratio
                gear.up_ratio = 1.0
                gear.down_ratio = 0.0
            physics.forward_gears = gears
        self.carla_actor.apply_physics_control(physics)

        def axle(wheels):   # wheel positions are in cm, world frame
            return np.mean([[w.position.x, w.position.y] for w in wheels], axis=0) / 100.0
        front, rear = axle(physics.wheels[:2]), axle(physics.wheels[2:4])
        wheel_base = float(np.linalg.norm(front - rear))
        location = self.carla_actor.get_transform().location
        offset = float(np.dot(rear - [location.x, location.y], (front - rear) / wheel_base))
        # right after spawning the reported transform can lag behind the wheel positions
        self.rear_axle_offset = offset if -wheel_base < offset < -0.5 else -wheel_base / 2.0

    def _steer_scale(self):
        """CARLA steer value for 100% Apollo steering at the current speed"""
        speed_kmh = self.get_vehicle_speed_abs(self.carla_actor) * 3.6
        curve = np.interp(speed_kmh, *zip(*self.steering_curve)) if self.steering_curve else 1.0
        return self.apollo_max_wheel_deg / (self.carla_max_wheel_deg * float(curve))

    def _rear_axle_pose(self):
        transform = self.carla_actor.get_transform()
        forward = transform.get_forward_vector()
        transform.location += carla.Location(forward.x * self.rear_axle_offset,
                                             forward.y * self.rear_axle_offset,
                                             forward.z * self.rear_axle_offset)
        return trans.carla_transform_to_cyber_pose(transform)

    def get_tf_msg(self):
        pose = self._rear_axle_pose()

        tf_msg = TransformStamped()
        tf_msg.header.timestamp_sec = self.node.get_time()
        tf_msg.header.frame_id = 'world'
        tf_msg.child_frame_id = 'localization'

        tf_msg.transform.translation.x = pose.position.x
        tf_msg.transform.translation.y = pose.position.y
        tf_msg.transform.translation.z = pose.position.z

        tf_msg.transform.rotation.qx = pose.orientation.qx
        tf_msg.transform.rotation.qy = pose.orientation.qy
        tf_msg.transform.rotation.qz = pose.orientation.qz
        tf_msg.transform.rotation.qw = pose.orientation.qw

        return tf_msg

    def send_vehicle_msgs(self):
        """
        send messages related to vehicle status

        :return:
        """
        vehicle_chassis = Chassis()
        vehicle_chassis.header.timestamp_sec = self.node.get_time()
        vehicle_chassis.header.frame_id = 'ego_vehicle'
        vehicle_chassis.engine_started = True
        vehicle_chassis.speed_mps = self.get_vehicle_speed_abs(self.carla_actor)
        vehicle_chassis.throttle_percentage = self.carla_actor.get_control().throttle * 100.0
        vehicle_chassis.brake_percentage = self.carla_actor.get_control().brake * 100.0
        vehicle_chassis.steering_percentage = (
            -self.carla_actor.get_control().steer / self._steer_scale() * 100.0
        )
        vehicle_chassis.parking_brake = self.carla_actor.get_control().hand_brake
        vehicle_chassis.driving_mode = Chassis.DrivingMode.COMPLETE_AUTO_DRIVE
        # Without a gear Apollo assumes neutral and cannot drive backwards. Off by default: in neutral the
        # speed controller keeps no integral, and the normal driving setup was tuned that way.
        if self.node.carla_parameters.get("report_gear", False):
            vehicle_chassis.gear_location = (
                Chassis.GearPosition.GEAR_REVERSE if self.carla_actor.get_control().reverse
                else Chassis.GearPosition.GEAR_DRIVE
            )
        self.vehicle_chassis_writer.write(vehicle_chassis)

        transform = self.carla_actor.get_transform()
        spectator = self.world.get_spectator()
        spectator.set_transform(
            carla.Transform(transform.location + carla.Location(x=-10 * math.cos(math.radians(transform.rotation.yaw)),
                                                                y=-10 * math.sin(math.radians(transform.rotation.yaw)),
                                                                z=15),
                            carla.Rotation(pitch=-45, yaw=transform.rotation.yaw)))

        tf_stampeds = TransformStampeds()
        tf_stampeds.transforms.append(self.get_tf_msg())
        self.tf_writer.write(tf_stampeds)
        self.write_localization()
    
    def write_localization(self):
        transform = self.carla_actor.get_transform()
        linear_vel = self.carla_actor.get_velocity()
        angular_vel = self.carla_actor.get_angular_velocity()
        accel = self.carla_actor.get_acceleration()

        localization_estimate = LocalizationEstimate()
        localization_estimate.header.timestamp_sec = self.node.get_time()
        localization_estimate.header.frame_id = "novatel"

        cyber_pose = self._rear_axle_pose()
        localization_estimate.pose.position.x = cyber_pose.position.x
        localization_estimate.pose.position.y = cyber_pose.position.y
        localization_estimate.pose.position.z = cyber_pose.position.z

        localization_estimate.pose.orientation.qx = cyber_pose.orientation.qx
        localization_estimate.pose.orientation.qy = cyber_pose.orientation.qy
        localization_estimate.pose.orientation.qz = cyber_pose.orientation.qz
        localization_estimate.pose.orientation.qw = cyber_pose.orientation.qw

        cyber_twist = trans.carla_velocity_to_cyber_twist(linear_vel, angular_vel)
        localization_estimate.pose.linear_velocity.x = cyber_twist.linear.x
        localization_estimate.pose.linear_velocity.y = cyber_twist.linear.y
        localization_estimate.pose.linear_velocity.z = cyber_twist.linear.z

        localization_estimate.pose.angular_velocity.x = cyber_twist.angular.x
        localization_estimate.pose.angular_velocity.y = cyber_twist.angular.y
        localization_estimate.pose.angular_velocity.z = cyber_twist.angular.z

        cyber_line_accel = trans.carla_acceleration_to_cyber_accel(accel)
        localization_estimate.pose.linear_acceleration.x = cyber_line_accel.linear.x
        localization_estimate.pose.linear_acceleration.y = cyber_line_accel.linear.y
        localization_estimate.pose.linear_acceleration.z = cyber_line_accel.linear.z

        roll, pitch, yaw = trans.cyber_quaternion_to_cyber_euler(cyber_pose.orientation)

        enu_accel_velocity = trans.n2b(
            pitch,
            roll,
            yaw,
            np.array(
                [
                    cyber_line_accel.linear.x,
                    cyber_line_accel.linear.y,
                    cyber_line_accel.linear.z,
                ]
            ),
        )
        localization_estimate.pose.linear_acceleration_vrf.x = enu_accel_velocity[0, 0]
        localization_estimate.pose.linear_acceleration_vrf.y = enu_accel_velocity[0, 1]
        localization_estimate.pose.linear_acceleration_vrf.z = enu_accel_velocity[0, 2]

        enu_angular_velocity = trans.n2b(
            pitch,
            roll,
            yaw,
            np.array(
                [cyber_twist.angular.x, cyber_twist.angular.y, cyber_twist.angular.z]
            ),
        )
        localization_estimate.pose.angular_velocity_vrf.x = enu_angular_velocity[0, 0]
        localization_estimate.pose.angular_velocity_vrf.y = enu_angular_velocity[0, 1]
        localization_estimate.pose.angular_velocity_vrf.z = enu_angular_velocity[0, 2]

        localization_estimate.pose.euler_angles.x = (
          transform.rotation.roll / 180 * math.pi
        )
        localization_estimate.pose.euler_angles.y = (
          transform.rotation.pitch / 180 * math.pi
        )
        localization_estimate.pose.euler_angles.z = (
          transform.rotation.yaw / 180 * math.pi
        )

        localization_estimate.pose.heading = math.radians(-transform.rotation.yaw)
        self.vehicle_pose_writer.write(localization_estimate)

    def update(self, frame, timestamp):
        """
        Function (override) to update this object.

        On update ego vehicle calculates and sends the new values for VehicleControl()

        :return:
        """
        self.send_vehicle_msgs()
        super(EgoVehicle, self).update(frame, timestamp)

    def destroy(self):
        """
        Function (override) to destroy this object.

        Terminate ROS readers
        Finally forward call to super class.

        :return:
        """
        super(EgoVehicle, self).destroy()

    def control_command_override(self, enable):
        """
        Set the vehicle control mode according to cyber topic
        """
        self.vehicle_control_override = enable.data

    def standstill_planned(self, command):
        """Auto hold for parking: Apollo's open space planner asks for speed 0 while it waits or has arrived, but the
        controller does not brake then and the car creeps."""
        lon = command.debug.simple_lon_debug
        v = self.carla_actor.get_velocity()
        return (command.debug.HasField("simple_lon_debug") and math.hypot(v.x, v.y) < 0.2
                and abs(lon.speed_reference) < 1e-3 and abs(lon.preview_speed_reference) < 1e-3
                and abs(lon.station_error) < 0.1)

    def hard_stop_planned(self, command):
        """True if the planner wants to stop at once but the controller hardly brakes. The stopping trajectory of the
        open space planner starts at the current speed in every cycle, so the controller never sees a speed error, and
        half a second ahead, where it looks for the deceleration, that is 0 already. Normal parking plans use 1 m/s2."""
        lon = command.debug.simple_lon_debug
        v = self.carla_actor.get_velocity()
        if not command.debug.HasField("simple_lon_debug") or not 0.2 <= math.hypot(v.x, v.y) < 3.0:
            return False
        braking = lon.acceleration_reference * lon.speed_reference < 0 and abs(lon.acceleration_reference) > 2.0
        return abs(lon.preview_speed_reference) < 1e-3 and (braking or abs(lon.speed_reference) < 1e-3)

    def control_command_updated(self, cyber_vehicle_control, manual_override):
        """
        Receive a ControlCommand msg and send to CARLA

        This function gets called whenever a ControlCommand is received.
        If the mode is valid (either normal or manual), the received ROS message is
        converted into carla.VehicleControl command and sent to CARLA.
        This bridge is not responsible for any restrictions on velocity or steering.
        It's just forwarding the ROS input to CARLA

        :param manual_override: manually override the vehicle control command
        :param cyber_vehicle_control: current vehicle control input received via ROS
        :type cyber_vehicle_control: ControlCommand
        :return:
        """
        if manual_override == self.vehicle_control_override:
            vehicle_control = VehicleControl()
            vehicle_control.throttle = cyber_vehicle_control.throttle / 100.0
            vehicle_control.brake = cyber_vehicle_control.brake / 100.0
            steer = -cyber_vehicle_control.steering_target / 100.0 * self._steer_scale()
            vehicle_control.steer = max(-1.0, min(1.0, steer))
            vehicle_control.hand_brake = cyber_vehicle_control.parking_brake
            vehicle_control.reverse = cyber_vehicle_control.gear_location == Chassis.GearPosition.GEAR_REVERSE
            if self.node.carla_parameters.get("report_gear", False) and self.standstill_planned(cyber_vehicle_control):
                vehicle_control.throttle, vehicle_control.brake = 0.0, 1.0
            elif self.node.carla_parameters.get("report_gear", False) and self.hard_stop_planned(cyber_vehicle_control):
                vehicle_control.throttle, vehicle_control.brake = 0.0, max(0.75, vehicle_control.brake)
            self.carla_actor.apply_control(vehicle_control)

    def enable_autopilot_updated(self, enable_auto_pilot):
        """
        Enable/disable auto pilot

        :param enable_auto_pilot: should the autopilot be enabled?
        :type enable_auto_pilot: BoolResult
        :return:
        """
        self.carla_actor.set_autopilot(enable_auto_pilot.value)

    @staticmethod
    def get_vector_length_squared(carla_vector):
        """
        Calculate the squared length of a carla_vector
        :param carla_vector: the carla vector
        :type carla_vector: carla.Vector3D
        :return: squared vector length
        :rtype: float64
        """
        return carla_vector.x * carla_vector.x + \
               carla_vector.y * carla_vector.y + \
               carla_vector.z * carla_vector.z

    @staticmethod
    def get_vehicle_speed_squared(carla_vehicle):
        """
        Get the squared speed of a carla vehicle
        :param carla_vehicle: the carla vehicle
        :type carla_vehicle: carla.Vehicle
        :return: squared speed of a carla vehicle [(m/s)^2]
        :rtype: float64
        """
        return EgoVehicle.get_vector_length_squared(carla_vehicle.get_velocity())

    @staticmethod
    def get_vehicle_speed_abs(carla_vehicle):
        """
        Get the absolute speed of a carla vehicle
        :param carla_vehicle: the carla vehicle
        :type carla_vehicle: carla.Vehicle
        :return: speed of a carla vehicle [m/s >= 0]
        :rtype: float64
        """
        speed = math.sqrt(EgoVehicle.get_vehicle_speed_squared(carla_vehicle))
        return speed
