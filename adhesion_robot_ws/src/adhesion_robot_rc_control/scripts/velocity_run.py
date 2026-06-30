#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy

from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode


# ============================================================
# 用户配置区：主要改这里
# ============================================================

PUBLISH_RATE_HZ = 20.0

# 是否自动切 OFFBOARD
AUTO_SET_OFFBOARD = True

# 是否自动 arm
AUTO_ARM = True

# 切 OFFBOARD 前，先持续发送 0 速度 setpoint 的时间
# PX4 Offboard 要求切入前已经持续收到 setpoint
PRE_SEND_TIME = 2.0

# 结束后停止多久
FINAL_STOP_TIME = 2.0

# 速度限幅，防止误填过大速度
MAX_ABS_VX = 0.60
MAX_ABS_VY = 0.60

# ============================================================
# 多段开环速度轨迹设置区
# ============================================================
#
# 每一段格式：
# {
#     "name": "动作名称",
#     "duration": 持续时间，单位 s,
#     "vx": x 方向速度，单位 m/s,
#     "vy": y 方向速度，单位 m/s,
# }
#
# 注意：
# 1. 对 Differential Rover，PX4 的 MAVLink generic velocity setpoint
#    通常主要使用 vx / vy，yaw_rate 可能不会按普通差速底盘那样生效。
# 2. vx / vy 的方向建议以 /mavros/local_position/pose 的 x/y 方向为准。
# 3. 第一次测试建议只用 vx，不要同时给 vy。
#
# 默认轨迹：
# 停止 1s -> 慢速前进 3s -> 停止 1s -> 慢速后退 2s -> 停止
MOTION_PLAN = [
    {
        "name": "initial_stop",
        "duration": 1.0,
        "vx": 0.0,
        "vy": 0.0,
    },
    {
        "name": "forward",
        "duration": 5.0,
        "vx": 0.0,
        "vy": 1.0,
    },
 #   {
 #       "name": "right",
 #       "duration": 5.0,
#      "vx": 1.0,
#        "vy": 0.0,
 #   },
    {
        "name": "backward",
        "duration": 5.0,
        "vx": 0.0,
        "vy": -1.0,
    },
#    {
#        "name": "right",
#        "duration": 5.0,
 #       "vx": 1.0,
 #       "vy": 0.0,
 #   },
    #     {
    #     "name": "forward",
    #     "duration": 5.0,
    #     "vx": 0.0,
    #     "vy": 1.0,
    # },
    #     {
    #     "name": "right",
    #     "duration": 5.0,
    #     "vx": 1.0,
    #     "vy": 0.0,
    # },
    # {
    #     "name": "backward",
    #     "duration": 30.0,
    #     "vx": 0.0,
    #     "vy": -1.0,
    # },
    # {
    #     "name": "right",
    #     "duration": 5.0,
    #     "vx": 1.0,
    #     "vy": 0.0,
    # },
    # {
    #     "name": "forward",
    #     "duration": 30.0,
    #     "vx": 0.0,
    #     "vy": 1.0,
    # }, 
    #         {
    #     "name": "right",
    #     "duration": 5.0,
    #     "vx": 1.0,
    #     "vy": 0.0,
    # },
    # {
    #     "name": "backward",
    #     "duration": 30.0,
    #     "vx": 0.0,
    #     "vy": -1.0,
    # },
    # {
    #     "name": "final_stop",
    #     "duration": 5.0,
    #     "vx": 0.0,
    #     "vy": 0.0,
    # },
]


class RoverOffboardVelocityPlanner:
    def __init__(self):
        rospy.init_node("rover_offboard_velocity_planner", anonymous=False)

        self.current_state = State()

        self.state_sub = rospy.Subscriber(
            "/mavros/state",
            State,
            self.state_cb,
            queue_size=10
        )

        self.setpoint_pub = rospy.Publisher(
            "/mavros/setpoint_raw/local",
            PositionTarget,
            queue_size=10
        )

        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")

        self.arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        self.rate_hz = rospy.get_param("~rate", PUBLISH_RATE_HZ)
        self.rate = rospy.Rate(self.rate_hz)

        self.auto_set_offboard = rospy.get_param("~auto_set_offboard", AUTO_SET_OFFBOARD)
        self.auto_arm = rospy.get_param("~auto_arm", AUTO_ARM)

        self.pre_send_time = rospy.get_param("~pre_send_time", PRE_SEND_TIME)
        self.final_stop_time = rospy.get_param("~final_stop_time", FINAL_STOP_TIME)

        self.max_abs_vx = rospy.get_param("~max_abs_vx", MAX_ABS_VX)
        self.max_abs_vy = rospy.get_param("~max_abs_vy", MAX_ABS_VY)

        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo("Rover offboard velocity planner initialized.")
        rospy.loginfo("Setpoint topic: /mavros/setpoint_raw/local")
        rospy.loginfo("rate: %.1f Hz", self.rate_hz)
        rospy.loginfo("auto_set_offboard: %s", str(self.auto_set_offboard))
        rospy.loginfo("auto_arm: %s", str(self.auto_arm))

    def state_cb(self, msg):
        self.current_state = msg

    @staticmethod
    def clamp(value, low, high):
        return max(low, min(high, value))

    def make_velocity_setpoint(self, vx, vy):
        """
        创建速度控制 PositionTarget。

        这里忽略：
        - 位置 x/y/z
        - z 速度
        - 加速度
        - yaw
        - yaw_rate

        只使用：
        - velocity.x
        - velocity.y
        """
        vx = self.clamp(float(vx), -self.max_abs_vx, self.max_abs_vx)
        vy = self.clamp(float(vy), -self.max_abs_vy, self.max_abs_vy)

        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()

        # 使用本地坐标系速度 setpoint
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        sp.type_mask = (
            PositionTarget.IGNORE_PX |
            PositionTarget.IGNORE_PY |
            PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_VZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW |
            PositionTarget.IGNORE_YAW_RATE
        )

        sp.velocity.x = vx
        sp.velocity.y = vy
        sp.velocity.z = 0.0

        return sp

    def publish_velocity_for(self, vx, vy, duration, action_name="unnamed"):
        rospy.loginfo(
            "Action: %s, duration=%.2f s, vx=%.3f m/s, vy=%.3f m/s",
            action_name,
            duration,
            vx,
            vy
        )

        start_time = rospy.Time.now()

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed >= duration:
                break

            sp = self.make_velocity_setpoint(vx, vy)
            self.setpoint_pub.publish(sp)
            self.rate.sleep()

    def publish_stop(self, duration):
        self.publish_velocity_for(
            vx=0.0,
            vy=0.0,
            duration=duration,
            action_name="stop"
        )

    def wait_for_connection(self):
        rospy.loginfo("Waiting for MAVROS connection...")

        while not rospy.is_shutdown() and not self.current_state.connected:
            self.setpoint_pub.publish(self.make_velocity_setpoint(0.0, 0.0))
            self.rate.sleep()

        rospy.loginfo("MAVROS connected.")

    def pre_send_setpoints(self):
        rospy.loginfo(
            "Pre-send zero velocity setpoints for %.2f s before OFFBOARD.",
            self.pre_send_time
        )

        self.publish_stop(duration=self.pre_send_time)

    def set_offboard_mode(self):
        rospy.loginfo("Trying to set OFFBOARD mode...")

        try:
            resp = self.mode_srv(base_mode=0, custom_mode="OFFBOARD")
            rospy.loginfo("Set OFFBOARD response: mode_sent=%s", str(resp.mode_sent))
        except rospy.ServiceException as e:
            rospy.logwarn("Failed to set OFFBOARD mode: %s", str(e))

    def arm_vehicle(self):
        rospy.loginfo("Trying to arm vehicle...")

        try:
            resp = self.arm_srv(True)
            rospy.loginfo("Arm response: success=%s, result=%s", str(resp.success), str(resp.result))
        except rospy.ServiceException as e:
            rospy.logwarn("Failed to arm vehicle: %s", str(e))

    def run_motion_plan(self):
        rospy.loginfo("Start motion plan. Total actions: %d", len(MOTION_PLAN))

        for action in MOTION_PLAN:
            if rospy.is_shutdown():
                break

            name = action.get("name", "unnamed")
            duration = float(action.get("duration", 0.0))
            vx = float(action.get("vx", 0.0))
            vy = float(action.get("vy", 0.0))

            self.publish_velocity_for(
                vx=vx,
                vy=vy,
                duration=duration,
                action_name=name
            )

        rospy.loginfo("Motion plan finished. Publish final stop.")
        self.publish_stop(duration=self.final_stop_time)

    def run(self):
        self.wait_for_connection()

        # 切 OFFBOARD 前必须先持续发送 setpoint
        self.pre_send_setpoints()

        if self.auto_set_offboard:
            self.set_offboard_mode()
            rospy.sleep(0.5)

        if self.auto_arm:
            self.arm_vehicle()
            rospy.sleep(0.5)

        # 切模式和 arm 后，先保持停止，避免突然动作
        self.publish_stop(duration=1.0)

        rospy.loginfo(
            "Current MAVROS state: connected=%s, armed=%s, mode=%s",
            str(self.current_state.connected),
            str(self.current_state.armed),
            self.current_state.mode
        )

        self.run_motion_plan()

    def on_shutdown(self):
        rospy.loginfo("Shutdown detected. Sending zero velocity setpoints.")

        try:
            for _ in range(20):
                sp = self.make_velocity_setpoint(0.0, 0.0)
                self.setpoint_pub.publish(sp)
                rospy.sleep(0.02)
        except Exception:
            pass


if __name__ == "__main__":
    node = RoverOffboardVelocityPlanner()
    node.run()