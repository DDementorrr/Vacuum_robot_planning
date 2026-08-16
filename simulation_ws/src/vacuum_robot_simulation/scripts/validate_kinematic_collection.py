#!/usr/bin/env python3

import math
import sys
import time

import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2


class KinematicCollectionValidator:
    def __init__(self):
        rospy.init_node("validate_kinematic_collection")
        self.model_name = rospy.get_param("~model_name", "r1_rover_mid360_drive")
        self.angular_speed = rospy.get_param("~angular_speed", 1.0)
        self.position_tolerance = rospy.get_param("~position_tolerance", 0.005)
        self.orientation_tolerance = rospy.get_param("~orientation_tolerance", 0.03)
        self.wall_timeout = rospy.get_param("~wall_timeout", 60.0)
        self.cloud_messages = 0
        self.cloud_points = 0
        self.publisher = rospy.Publisher(
            "/simulation/rover/cmd_vel", Twist, queue_size=5
        )
        self.model_state = rospy.ServiceProxy(
            "/gazebo/get_model_state", GetModelState
        )
        rospy.Subscriber(
            "/livox/lidar/pointcloud", PointCloud2, self.cloud_callback, queue_size=1
        )

    def cloud_callback(self, message):
        self.cloud_messages += 1
        self.cloud_points += message.width * message.height

    def pose(self):
        response = self.model_state(self.model_name, "world")
        if not response.success:
            raise RuntimeError(response.status_message)
        return response.pose

    @staticmethod
    def distance(first, second):
        return math.sqrt(
            (first.x - second.x) ** 2
            + (first.y - second.y) ** 2
            + (first.z - second.z) ** 2
        )

    @staticmethod
    def orientation_distance(first, second):
        dot = abs(
            first.x * second.x
            + first.y * second.y
            + first.z * second.z
            + first.w * second.w
        )
        return 2.0 * math.acos(min(1.0, max(-1.0, dot)))

    def stop(self):
        for _ in range(10):
            self.publisher.publish(Twist())
            time.sleep(0.01)

    def run(self):
        rospy.wait_for_service("/gazebo/get_model_state", timeout=30.0)
        deadline = time.monotonic() + self.wall_timeout
        while self.publisher.get_num_connections() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("等待差速控制订阅者超时")
            time.sleep(0.05)
        while self.cloud_messages == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("等待 MID360 点云超时")
            time.sleep(0.05)

        start = self.pose()
        command = Twist()
        command.angular.z = self.angular_speed
        duration = 2.0 * math.pi / abs(self.angular_speed)
        start_time = rospy.Time.now()
        maximum_displacement = 0.0
        rate = rospy.Rate(30.0)
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed >= duration:
                break
            if time.monotonic() > deadline:
                raise RuntimeError("一整圈运动未在墙钟超时前完成")
            self.publisher.publish(command)
            maximum_displacement = max(
                maximum_displacement,
                self.distance(start.position, self.pose().position),
            )
            rate.sleep()
        self.stop()
        time.sleep(0.2)
        finish = self.pose()
        final_displacement = self.distance(start.position, finish.position)
        orientation_error = self.orientation_distance(
            start.orientation, finish.orientation
        )
        print("完整圆周目标: {:.6f} rad".format(2.0 * math.pi))
        print("最大位置偏移: {:.6f} m".format(maximum_displacement))
        print("最终位置偏移: {:.6f} m".format(final_displacement))
        print("整圈姿态闭合误差: {:.6f} rad".format(orientation_error))
        print(
            "运动期间点云: {} 帧, {} 点".format(
                self.cloud_messages, self.cloud_points
            )
        )
        if maximum_displacement > self.position_tolerance:
            raise RuntimeError("原地转向期间模型位置跳变超过阈值")
        if orientation_error > self.orientation_tolerance:
            raise RuntimeError("一整圈后的姿态闭合误差超过阈值")
        if self.cloud_points == 0:
            raise RuntimeError("运动期间未收到有效点云")


if __name__ == "__main__":
    validator = KinematicCollectionValidator()
    try:
        validator.run()
    except (RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        validator.stop()
        rospy.logerr(str(error))
        sys.exit(1)
