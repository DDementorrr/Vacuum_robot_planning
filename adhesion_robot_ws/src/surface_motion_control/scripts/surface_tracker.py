#!/usr/bin/env python3
"""基于完整机体姿态的曲面差速几何跟踪；不使用 Gazebo 真值。"""
import csv
import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, String, UInt32
from std_srvs.srv import SetBool, SetBoolResponse
from tf.transformations import quaternion_matrix, quaternion_from_matrix, euler_matrix


def load_path(filename, translation, rpy):
    world = euler_matrix(*rpy)
    world[:3, 3] = translation
    if not np.isfinite(world).all():
        raise ValueError("轨迹坐标变换必须有限")
    result = []
    with open(filename, newline="") as stream:
        for row in csv.DictReader(stream):
            p = np.array([float(row[k]) for k in ("x", "y", "z")])
            q = np.array([float(row[k]) for k in ("qx", "qy", "qz", "qw")])
            if not np.isfinite(p).all() or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1) > 0.01:
                raise ValueError("轨迹包含无效位置或四元数")
            pose = quaternion_matrix(q)
            pose[:3, 3] = p
            result.append(world @ pose)
    if len(result) < 2:
        raise ValueError("至少需要两个机体轨迹点")
    return result


class Tracker:
    def __init__(self):
        self.lock = threading.RLock()
        self.path = load_path(rospy.get_param("~trajectory_csv"), rospy.get_param("~path_translation", [0,0,0]), rospy.get_param("~path_rpy", [0,0,0]))
        self.arc = np.r_[0.0,np.cumsum([np.linalg.norm(b[:3,3]-a[:3,3]) for a,b in zip(self.path,self.path[1:])])]
        self.lookahead = float(rospy.get_param("~lookahead",0.25))
        if not 0.1 <= self.lookahead <= 0.5:
            raise ValueError("lookahead 必须在 [0.1,0.5] m 内")
        self.index = int(rospy.get_param("~start_index", 0))
        if not 0 <= self.index < len(self.path):
            raise ValueError("start_index 超出轨迹范围")
        self.enabled = bool(rospy.get_param("~enabled", False))
        self.speed = float(rospy.get_param("~speed", 0.08))
        if not 0 < self.speed <= 0.3:
            raise ValueError("speed 必须在 (0,0.3] m/s 内")
        self.odom = None
        self.healthy = False
        self.health_time = rospy.Time(0)
        self.commands = rospy.Publisher(rospy.get_param("~command_topic", "/robot/cmd_vel"), Twist, queue_size=1)
        self.status = rospy.Publisher("~status", String, queue_size=1, latch=True)
        self.indices = rospy.Publisher("~index", UInt32, queue_size=1)
        self.path_pub = rospy.Publisher("~path", Path, queue_size=1, latch=True)
        self.target = rospy.Publisher("~target", PoseStamped, queue_size=1)
        rospy.Subscriber("/localization/odom", Odometry, self.receive, queue_size=1)
        rospy.Subscriber("/localization/valid", Bool, self.health, queue_size=1)
        rospy.Service("~enable", SetBool, self.enable)
        rospy.on_shutdown(lambda: self.commands.publish(Twist()))
        msg = Path(); msg.header.frame_id = "world"
        for p in self.path:
            pose = PoseStamped(); pose.header.frame_id = "world"
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p[:3, 3]
            q = quaternion_from_matrix(p)
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
            msg.poses.append(pose)
        self.path_pub.publish(msg)
        self.path_message = msg
        rospy.Timer(rospy.Duration(0.05), self.tick)

    def receive(self, message):
        with self.lock:
            self.odom = message

    def health(self, message):
        with self.lock:
            self.healthy = message.data
            self.health_time = rospy.Time.now()

    def enable(self, request):
        with self.lock:
            self.enabled = request.data
            if not self.enabled:
                self.commands.publish(Twist())
        return SetBoolResponse(True, "跟踪已开启" if request.data else "已停车")

    def tick(self, _):
        with self.lock:
            command = Twist()
            state = "disabled"
            try:
                if self.enabled:
                    now = rospy.Time.now()
                    if self.odom is None or not self.healthy or not 0 <= (now-self.health_time).to_sec() < 0.5 or not 0 <= (now-self.odom.header.stamp).to_sec() < 0.5:
                        raise ValueError("定位未就绪或超时")
                    if self.odom.header.frame_id != "world" or self.odom.child_frame_id != "base_link_lio":
                        raise ValueError("定位坐标系不匹配")
                    p = self.odom.pose.pose
                    q = np.array([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
                    position = np.array([p.position.x,p.position.y,p.position.z])
                    if not np.isfinite(position).all() or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1) > 0.01:
                        raise ValueError("无效定位")
                    rotation = quaternion_matrix(q)[:3,:3]
                    # Bound closest-point search by arc length so nearby rings cannot be skipped.
                    stop = min(len(self.path),int(np.searchsorted(self.arc,self.arc[self.index]+0.5))+1)
                    candidate = self.index + int(np.argmin([np.linalg.norm(p[:3,3]-position) for p in self.path[self.index:stop]]))
                    target_index=min(len(self.path)-1,int(np.searchsorted(self.arc,self.arc[candidate]+self.lookahead)))
                    target = self.path[target_index]
                    error = rotation.T @ (target[:3,3]-position)
                    distance = np.linalg.norm(error)
                    if distance > 0.75 or abs(error[2]) > 0.25 or rotation[:,2].dot(target[:3,2]) < 0.7:
                        raise ValueError("超出曲面路径捕获范围，需检查初始位置、外参与地图对齐")
                    self.index = candidate
                    remaining=rotation.T @ (self.path[-1][:3,3]-position)
                    if self.arc[-1]-self.arc[self.index] < 0.10 and np.linalg.norm(remaining[:2]) < 0.04:
                        self.enabled = False; state = "completed"
                    else:
                        yaw_error = math.atan2(error[1],error[0])
                        if abs(yaw_error) > 0.8:
                            command.angular.z=max(-0.4,min(0.4,2.0*yaw_error))
                        else:
                            command.linear.x=min(self.speed,max(0.02,np.linalg.norm(error[:2])))*math.cos(yaw_error)
                            curvature=2.0*error[1]/max(0.01,float(error[:2].dot(error[:2])))
                            command.angular.z=max(-0.4,min(0.4,command.linear.x*curvature))
                        state = "tracking"
                    self.target.publish(self.path_message.poses[target_index])
                    self.indices.publish(UInt32(data=self.index))
            except ValueError as error:
                state = str(error)
            self.commands.publish(command)
            self.status.publish(String(data=state))


if __name__ == "__main__":
    rospy.init_node("surface_tracker")
    Tracker()
    rospy.spin()
