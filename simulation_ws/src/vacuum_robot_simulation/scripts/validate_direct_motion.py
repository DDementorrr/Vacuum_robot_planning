#!/usr/bin/env python3

import math
import sys
import time

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import Twist


class DirectMotionValidator:
    def __init__(self):
        rospy.init_node("validate_direct_motion", anonymous=True)
        self.model_name = rospy.get_param("~model_name", "r1_rover_mid360")
        self.speed = rospy.get_param("~speed", 0.2)
        self.duration = rospy.get_param("~duration", 1.0)
        self.minimum_displacement = rospy.get_param("~minimum_displacement", 0.02)
        self.maximum_vertical_change = rospy.get_param("~maximum_vertical_change", 0.2)
        self.publisher = rospy.Publisher(
            "/simulation/rover/cmd_vel", Twist, queue_size=5
        )
        self.model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState
        )

    def position(self):
        response = self.model_state(self.model_name, "world")
        if not response.success:
            raise RuntimeError(response.status_message)
        return response.pose.position

    def publish_for(self, speed, duration):
        command = Twist()
        command.linear.x = speed
        deadline = time.monotonic() + duration
        rate = rospy.Rate(30)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            self.publisher.publish(command)
            rate.sleep()

    def run(self):
        rospy.wait_for_service("/gazebo/get_model_state", timeout=30.0)
        deadline = time.monotonic() + 30.0
        while self.publisher.get_num_connections() == 0:
            if time.monotonic() >= deadline:
                raise RuntimeError("direct drive subscriber was not available")
            time.sleep(0.1)

        self.publish_for(0.0, 0.5)
        start = self.position()
        self.publish_for(self.speed, self.duration)
        self.publish_for(0.0, 0.5)
        finish = self.position()

        dx = finish.x - start.x
        dy = finish.y - start.y
        dz = finish.z - start.z
        horizontal = math.hypot(dx, dy)
        print(
            f"Direct motion: dx={dx:.4f} dy={dy:.4f} dz={dz:.4f} "
            f"horizontal={horizontal:.4f} m"
        )
        if horizontal < self.minimum_displacement:
            raise RuntimeError("rover did not reach the minimum displacement")
        if abs(dz) > self.maximum_vertical_change:
            raise RuntimeError("rover left the expected blade surface")


if __name__ == "__main__":
    try:
        DirectMotionValidator().run()
    except (rospy.ROSException, rospy.ServiceException, RuntimeError) as error:
        rospy.logerr(str(error))
        sys.exit(1)
