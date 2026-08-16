#!/usr/bin/env python3

import math
import sys
import time

import rospy
from gazebo_msgs.srv import GetModelState
from mavros_msgs.msg import ManualControl, State
from mavros_msgs.srv import CommandBool, SetMode


class RoverMotionValidator:
    def __init__(self):
        rospy.init_node("validate_rover_motion", anonymous=True)
        self.state = State()
        self.rate_hz = rospy.get_param("~rate", 50.0)
        self.model_name = rospy.get_param("~model_name", "r1_rover_mid360")
        self.throttle_offset = rospy.get_param("~throttle_offset", 100)
        self.duration = rospy.get_param("~duration", 1.0)
        self.minimum_displacement = rospy.get_param("~minimum_displacement", 0.02)
        self.maximum_displacement = rospy.get_param("~maximum_displacement", 1.0)
        self.maximum_vertical_change = rospy.get_param("~maximum_vertical_change", 0.2)

        self.publisher = rospy.Publisher(
            "/mavros/manual_control/send", ManualControl, queue_size=10
        )
        rospy.Subscriber("/mavros/state", State, self._state_callback, queue_size=10)
        self.arm_service = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_service = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.model_state_service = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState
        )

    def _state_callback(self, message):
        self.state = message

    def _message(self, throttle):
        message = ManualControl()
        message.header.stamp = rospy.Time.now()
        message.x = 0.0
        message.y = 0.0
        message.z = 1000.0 * max(0.0, min(1.0, 0.5 + throttle))
        message.r = 0.0
        message.buttons = 0
        return message

    def _publish_for(self, throttle, duration):
        rate = rospy.Rate(self.rate_hz)
        deadline = time.monotonic() + duration
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            self.publisher.publish(self._message(throttle))
            rate.sleep()

    def _wait_for_connection(self):
        deadline = time.monotonic() + 30.0
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown() and not self.state.connected:
            self.publisher.publish(self._message(0.0))
            if time.monotonic() >= deadline:
                raise RuntimeError("MAVROS did not connect within 30 seconds")
            rate.sleep()

    def _prepare_px4(self):
        rospy.wait_for_service("/mavros/cmd/arming", timeout=10.0)
        rospy.wait_for_service("/mavros/set_mode", timeout=10.0)
        self._publish_for(0.0, 1.0)
        if not self.mode_service(base_mode=0, custom_mode="MANUAL").mode_sent:
            raise RuntimeError("PX4 rejected MANUAL mode")
        self._publish_for(0.0, 0.5)
        if not self.arm_service(value=True).success:
            raise RuntimeError("PX4 rejected arming")

    def _model_position(self):
        response = self.model_state_service(self.model_name, "world")
        if not response.success:
            raise RuntimeError(response.status_message)
        return response.pose.position

    def run(self):
        rospy.wait_for_service("/gazebo/get_model_state", timeout=30.0)
        self._wait_for_connection()
        self._prepare_px4()
        start = self._model_position()

        try:
            throttle = self.throttle_offset / 500.0
            self._publish_for(throttle, self.duration)
            self._publish_for(0.0, 1.0)
            finish = self._model_position()
        finally:
            self._publish_for(0.0, 0.2)
            self.arm_service(value=False)

        dx = finish.x - start.x
        dy = finish.y - start.y
        dz = finish.z - start.z
        horizontal = math.hypot(dx, dy)
        print(
            f"Rover motion: dx={dx:.4f} dy={dy:.4f} dz={dz:.4f} "
            f"horizontal={horizontal:.4f} m"
        )
        if horizontal < self.minimum_displacement:
            raise RuntimeError("rover did not reach the minimum displacement")
        if horizontal > self.maximum_displacement:
            raise RuntimeError("rover displacement exceeded the safe test limit")
        if abs(dz) > self.maximum_vertical_change:
            raise RuntimeError("rover left the expected contact surface")


if __name__ == "__main__":
    try:
        RoverMotionValidator().run()
    except (rospy.ROSException, rospy.ServiceException, RuntimeError) as error:
        rospy.logerr(str(error))
        sys.exit(1)
