#!/usr/bin/env python3
"""用世界坐标 Pose 驱动静态小车，扫描叶片包络体的多个外侧路径。"""

import math
import rospy
from geometry_msgs.msg import PoseStamped


def linspace(start, end, step):
    if step <= 0.0:
        raise ValueError("步长必须大于 0")
    count = max(1, int(math.ceil(abs(end - start) / step)))
    return [start + (end - start) * index / count for index in range(count + 1)]


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class RoverPoseScan:
    def __init__(self):
        rospy.init_node("rover_pose_scan")
        self.publisher = rospy.Publisher(
            rospy.get_param("~command_topic", "/simulation/rover/pose_cmd"),
            PoseStamped,
            queue_size=2,
        )
        self.frame_id = rospy.get_param("~frame_id", "world")
        self.dwell = float(rospy.get_param("~dwell", 0.5))
        self.speed = float(rospy.get_param("~speed", 0.15))
        self.publish_rate = float(rospy.get_param("~publish_rate", 50.0))
        self.x_min = float(rospy.get_param("~x_min", 0.5))
        self.x_max = float(rospy.get_param("~x_max", 14.5))
        self.x_step = float(rospy.get_param("~x_step", 0.5))
        self.y_front = float(rospy.get_param("~y_front", -3.0))
        self.y_back = float(rospy.get_param("~y_back", 4.5))
        self.y_step = float(rospy.get_param("~y_step", 0.5))
        self.z_low = float(rospy.get_param("~z_low", 1.8))
        self.z_high = float(rospy.get_param("~z_high", 6.8))
        self.z_step = float(rospy.get_param("~z_step", 0.4))
        self.yaw = float(rospy.get_param("~yaw", 0.0))

    def path(self):
        xs = linspace(self.x_min, self.x_max, self.x_step)
        ys = linspace(self.y_front, self.y_back, self.y_step)
        zs = linspace(self.z_low, self.z_high, self.z_step)
        mid_x = 0.5 * (self.x_min + self.x_max)
        mid_y = 0.5 * (self.y_front + self.y_back)
        mid_z = 0.5 * (self.z_low + self.z_high)
        waypoints = []

        # 叶片轴向两侧的往返扫描。
        for y in (self.y_front, self.y_back):
            for z in (self.z_low, mid_z, self.z_high):
                line = xs if len(waypoints) % 2 == 0 else list(reversed(xs))
                waypoints.extend((x, y, z) for x in line)

        # 上下边界的横向扫描，补足叶片两侧弯曲区域。
        for z in (self.z_low, self.z_high):
            for x in (self.x_min, mid_x, self.x_max):
                line = ys if len(waypoints) % 2 == 0 else list(reversed(ys))
                waypoints.extend((x, y, z) for y in line)

        # 端部和中部的竖向扫描，避免只采集到叶片上表面。
        for x in (self.x_min, mid_x, self.x_max):
            for y in (self.y_front, mid_y, self.y_back):
                line = zs if len(waypoints) % 2 == 0 else list(reversed(zs))
                waypoints.extend((x, y, z) for z in line)
        return waypoints

    def publish_waypoint(self, x, y, z):
        message = PoseStamped()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.frame_id
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.position.z = z
        qx, qy, qz, qw = quaternion_from_yaw(self.yaw)
        message.pose.orientation.x = qx
        message.pose.orientation.y = qy
        message.pose.orientation.z = qz
        message.pose.orientation.w = qw
        self.publisher.publish(message)

    def publish_for(self, point, duration):
        """在指定位置保持足够时间，让雷达完成若干完整扫描帧。"""
        deadline = rospy.Time.now() + rospy.Duration.from_sec(duration)
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            self.publish_waypoint(*point)
            rate.sleep()

    def move_segment(self, start, end):
        """以恒定线速度插值发布位置，禁止跨 waypoint 突变。"""
        distance = math.sqrt(sum((b - a) ** 2 for a, b in zip(start, end)))
        if distance <= 1.0e-9:
            return
        duration = distance / self.speed
        begin = rospy.Time.now()
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - begin).to_sec()
            alpha = min(1.0, max(0.0, elapsed / duration))
            point = tuple(a + alpha * (b - a) for a, b in zip(start, end))
            self.publish_waypoint(*point)
            if alpha >= 1.0:
                return
            rate.sleep()

    def run(self):
        waypoints = self.path()
        if self.speed <= 0.0 or self.publish_rate <= 0.0 or self.dwell < 0.0:
            raise ValueError("speed 和 publish_rate 必须大于 0，dwell 不能小于 0")
        rospy.loginfo(
            "三维包络扫描启动，共 %d 个位置点，速度 %.3f m/s，驻留 %.3f s，发布 %.1f Hz",
            len(waypoints), self.speed, self.dwell, self.publish_rate)
        previous = waypoints[0]
        self.publish_for(previous, self.dwell)
        for point in waypoints[1:]:
            if rospy.is_shutdown():
                return
            self.move_segment(previous, point)
            self.publish_for(point, self.dwell)
            previous = point
        rospy.loginfo("三维包络扫描完成；请调用 /raw_cloud_collector/save 保存原始点云")
        self.publish_for(previous, self.dwell)


if __name__ == "__main__":
    try:
        RoverPoseScan().run()
    except (rospy.ROSException, ValueError) as error:
        rospy.logfatal("位置扫描失败: %s", error)
        raise SystemExit(1)
