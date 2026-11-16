#!/usr/bin/env python3
"""完整 SE(3) 外参转换；启动对齐与连续定位反馈分离。"""
import copy
import math
import threading
import numpy as np
import rospy
import tf
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from tf.transformations import euler_matrix, quaternion_matrix, quaternion_from_matrix, quaternion_slerp


def transform(position, quaternion):
    q = np.asarray(quaternion, dtype=float)
    if not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1.0) > 0.05:
        raise ValueError("无效位姿四元数")
    result = quaternion_matrix(q / np.linalg.norm(q))
    result[:3, 3] = position
    if not np.isfinite(result).all():
        raise ValueError("无效位置")
    return result


def pose_matrix(pose):
    return transform([pose.position.x, pose.position.y, pose.position.z],
                     [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])


def configured(prefix):
    result = euler_matrix(*rospy.get_param("~" + prefix + "_rpy"))
    result[:3, 3] = rospy.get_param("~" + prefix + "_translation")
    if not np.isfinite(result).all():
        raise ValueError("外参包含非有限值")
    return result


class Bridge:
    def __init__(self):
        backend, profile = rospy.get_param("~backend"), rospy.get_param("~profile")
        if backend not in ("pointlio", "fastlio") or profile not in ("sim", "real"):
            raise ValueError("backend 必须为 pointlio/fastlio；profile 必须为 sim/real")
        self.imu_base = configured("imu_from_base")
        self.world_map = configured("world_from_map")
        self.ready = bool(rospy.get_param("~calibrated", False))
        self.auto_align = bool(rospy.get_param("~sim_initial_alignment", False))
        if self.auto_align and profile != "sim":
            raise ValueError("实机禁止使用仿真初始对齐")
        self.initial = None
        self.registration = None
        self.registration_stamp = rospy.Time(0)
        self.map_correction = bool(rospy.get_param("~map_correction", False))
        self.previous = None
        self.last_stamp = None
        self.first_stamp = None
        self.fault = False
        self.lock = threading.RLock()
        self.local = rospy.Publisher("/lio/odom", Odometry, queue_size=10)
        self.world = rospy.Publisher("/localization/odom", Odometry, queue_size=10)
        self.valid = rospy.Publisher("/localization/valid", Bool, queue_size=1, latch=True)
        self.local_valid = rospy.Publisher("/lio/valid", Bool, queue_size=1, latch=True)
        self.status = rospy.Publisher("/localization/status", String, queue_size=1, latch=True)
        self.tf = tf.TransformBroadcaster()
        if self.auto_align:
            rospy.Subscriber("/simulation/surface_initial_pose", PoseStamped, self.initial_pose, queue_size=1)
        rospy.Subscriber("/lio/raw_odom", Odometry, self.callback, queue_size=30)
        rospy.Subscriber("/localization/map_alignment", TransformStamped, self.align, queue_size=1)
        rospy.Timer(rospy.Duration(0.1), self.watchdog)

    def initial_pose(self, message):
        with self.lock:
            if self.initial is None and message.header.frame_id == "world":
                self.initial = pose_matrix(message.pose)

    def align(self, message):
        if not self.map_correction or message.header.frame_id != "world" or message.child_frame_id != "camera_init":
            return
        t, q = message.transform.translation, message.transform.rotation
        with self.lock:
            try:
                self.registration = transform([t.x,t.y,t.z],[q.x,q.y,q.z,q.w])
                self.registration_stamp = message.header.stamp
            except ValueError:
                rospy.logerr_throttle(2.0,"无效地图配准")

    def watchdog(self, _):
        with self.lock:
            age = math.inf if self.last_stamp is None else (rospy.Time.now() - self.last_stamp).to_sec()
            warmed = self.first_stamp is not None and self.last_stamp is not None and (self.last_stamp-self.first_stamp).to_sec() > 5.0
            valid = self.ready and warmed and not self.fault and 0 <= age < 0.5
            map_ready = not self.map_correction or (self.registration is not None and 0 <= (rospy.Time.now()-self.registration_stamp).to_sec() < 2.0)
            valid = valid and map_ready
            self.local_valid.publish(Bool(data=warmed and not self.fault and 0 <= age < 0.5))
            self.valid.publish(Bool(data=valid))
            self.status.publish(String(data="ready" if valid else
                                       "latched_pose_fault" if self.fault else
                                       "map_registration_unavailable" if not map_ready else
                                       "calibration_required" if not self.ready else "stale_odometry"))

    def callback(self, message):
        with self.lock:
            try:
                if message.header.frame_id != "camera_init" or message.child_frame_id != "body":
                    raise ValueError("预期 camera_init <- body 原始里程计")
                if self.last_stamp is not None and message.header.stamp <= self.last_stamp:
                    return
                matrix = pose_matrix(message.pose.pose) @ self.imu_base
                if self.previous is not None and self.first_stamp is not None and (message.header.stamp-self.first_stamp).to_sec() > 5.0:
                    rotation = self.previous[:3, :3].T @ matrix[:3, :3]
                    angle = math.acos(np.clip((np.trace(rotation) - 1) / 2, -1, 1))
                    dt = (message.header.stamp-self.last_stamp).to_sec()
                    distance = np.linalg.norm(matrix[:3, 3] - self.previous[:3, 3])
                    if distance > 0.3 or angle > 0.5 or distance/max(dt,0.01) > 0.8 or angle/max(dt,0.01) > 1.5:
                        raise ValueError("LIO 位姿跳变，需停车检查并重新启动定位")
                self.previous = matrix
                self.last_stamp = message.header.stamp
                if self.first_stamp is None:
                    self.first_stamp = self.last_stamp
                if self.auto_align and not self.ready and self.initial is not None and (self.last_stamp - self.first_stamp).to_sec() > 5.0:
                    self.world_map = self.initial @ np.linalg.inv(matrix)
                    self.ready = True
                    rospy.logwarn("仿真使用已知初始位姿完成一次地图对齐；不再读取运动真值")
                self.publish(self.local, message, matrix, "camera_init")
                if self.ready and not self.fault:
                    if self.registration is not None and 0 <= (self.last_stamp-self.registration_stamp).to_sec() < 2.0:
                        self.world_map[:3,3] += 0.2*(self.registration[:3,3]-self.world_map[:3,3])
                        q = quaternion_slerp(quaternion_from_matrix(self.world_map),quaternion_from_matrix(self.registration),0.2)
                        self.world_map[:3,:3] = quaternion_matrix(q)[:3,:3]
                    self.publish(self.world, message, self.world_map @ matrix, "world")
                    self.tf.sendTransform(self.world_map[:3, 3], quaternion_from_matrix(self.world_map),
                                          message.header.stamp, "camera_init", "world")
            except ValueError as error:
                self.fault = True
                self.valid.publish(Bool(data=False))
                self.local_valid.publish(Bool(data=False))
                rospy.logerr_throttle(2.0, str(error))

    def publish(self, publisher, source, matrix, frame):
        output = copy.deepcopy(source)
        output.header.frame_id = frame
        output.child_frame_id = "base_link_lio"
        output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = matrix[:3, 3]
        q = quaternion_from_matrix(matrix)
        output.pose.pose.orientation.x, output.pose.pose.orientation.y, output.pose.pose.orientation.z, output.pose.pose.orientation.w = q
        # Upstream twist is not consistently populated; do not present it as measured velocity.
        output.twist.twist = type(output.twist.twist)()
        output.twist.covariance = (np.eye(6) * 1e6).ravel().tolist()
        # Conservative placeholder: backend covariance conventions differ and need calibration.
        output.pose.covariance = (np.eye(6) * 1e3).ravel().tolist()
        publisher.publish(output)


if __name__ == "__main__":
    rospy.init_node("lio_pose_bridge")
    Bridge()
    rospy.spin()
