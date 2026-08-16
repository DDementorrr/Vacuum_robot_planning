#!/usr/bin/env python3

import math
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class SurfaceMotionValidator:
    def __init__(self):
        rospy.init_node("validate_surface_motion")
        self.speed = rospy.get_param("~speed", 0.12)
        self.angular_speed = rospy.get_param("~angular_speed", 0.0)
        self.duration = rospy.get_param("~duration", 4.0)
        self.minimum_distance = rospy.get_param("~minimum_distance", 0.30)
        self.minimum_angle = rospy.get_param("~minimum_angle", 0.005)
        self.wall_timeout = rospy.get_param("~wall_timeout", 120.0)
        self.odometry = None
        self.contact = None
        self.contact_lost = False
        self.monitor_contact = False
        self.publisher = rospy.Publisher(
            "/simulation/rover_surface/cmd_vel", Twist, queue_size=5
        )
        rospy.Subscriber(
            "/simulation/rover_surface/odom", Odometry, self.odometry_callback
        )
        rospy.Subscriber(
            "/simulation/rover_surface/contact_valid", Bool, self.contact_callback
        )

    def odometry_callback(self, message):
        self.odometry = message

    def contact_callback(self, message):
        self.contact = message.data
        if self.monitor_contact and not message.data:
            self.contact_lost = True

    @staticmethod
    def position(message):
        point = message.pose.pose.position
        return (point.x, point.y, point.z)

    @staticmethod
    def orientation(message):
        quat = message.pose.pose.orientation
        return (quat.x, quat.y, quat.z, quat.w)

    @staticmethod
    def angular_distance(first, second):
        dot = abs(sum(a * b for a, b in zip(first, second)))
        dot = min(1.0, max(-1.0, dot))
        return 2.0 * math.acos(dot)

    def stop(self):
        for _ in range(10):
            self.publisher.publish(Twist())
            time.sleep(0.01)

    def run(self):
        wall_deadline = time.monotonic() + self.wall_timeout
        while not rospy.is_shutdown() and (self.odometry is None or not self.contact):
            if time.monotonic() > wall_deadline:
                raise RuntimeError("等待曲面里程计或接触状态超时")
            time.sleep(0.05)
        while not rospy.is_shutdown() and self.publisher.get_num_connections() == 0:
            if time.monotonic() > wall_deadline:
                raise RuntimeError("等待曲面控制订阅者连接超时")
            time.sleep(0.05)
        self.monitor_contact = True

        initial_position = self.position(self.odometry)
        initial_orientation = self.orientation(self.odometry)
        start_sim_time = rospy.Time.now()
        command = Twist()
        command.linear.x = self.speed
        command.angular.z = self.angular_speed
        rate = rospy.Rate(30.0)
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_sim_time).to_sec()
            if elapsed >= self.duration:
                break
            if time.monotonic() > wall_deadline:
                raise RuntimeError("曲面运动未在墙钟超时前完成")
            self.publisher.publish(command)
            rate.sleep()
        self.stop()
        time.sleep(0.2)

        final_position = self.position(self.odometry)
        final_orientation = self.orientation(self.odometry)
        distance = math.sqrt(
            sum((end - start) ** 2 for start, end in zip(initial_position, final_position))
        )
        angle = self.angular_distance(initial_orientation, final_orientation)
        print("surface_distance={:.4f} m".format(distance))
        print("surface_orientation_change={:.6f} rad".format(angle))
        print(
            "command_linear={:.4f} m/s command_angular={:.4f} rad/s".format(
                self.speed, self.angular_speed
            )
        )
        print("initial_orientation={}".format(initial_orientation))
        print("final_orientation={}".format(final_orientation))
        print("contact_lost={}".format(self.contact_lost))
        if self.contact_lost:
            raise RuntimeError("运动期间曲面采样失效")
        if distance < self.minimum_distance:
            raise RuntimeError("曲面位移不足")
        if angle < self.minimum_angle:
            raise RuntimeError("姿态变化不足，未证明曲面法向跟随")


if __name__ == "__main__":
    validator = SurfaceMotionValidator()
    try:
        validator.run()
    except (RuntimeError, rospy.ROSException) as error:
        validator.stop()
        rospy.logerr(str(error))
        sys.exit(1)
