#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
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
MAX_ABS_VX = 0.30
MAX_ABS_VY = 0.30

# yaw rate 限幅，单位 deg/s
# 第一次测试建议不要太大，比如 10~30 deg/s
MAX_ABS_YAW_RATE_DEG_S = 30.0


# ============================================================
# 多段开环速度 + yaw rate 轨迹设置区
# ============================================================
#
# 每一段格式：
# {
#     "name": "动作名称",
#     "duration": 持续时间，单位 s,
#     "vx": x 方向速度，单位 m/s,
#     "vy": y 方向速度，单位 m/s,
#     "yaw_rate_deg_s": 偏航角速度，单位 deg/s
# }
#
# 注意：
# 1. yaw_rate_deg_s 是偏航角速度，不是偏航角。
# 2. yaw_rate_deg_s > 0 和 < 0 分别对应两个转向方向，具体正负方向需要实车测试确认。
# 3. 对 Differential Rover，某些 PX4 版本可能会忽略 generic velocity setpoint 里的 yaw_rate。
#    如果 yaw_rate 没有效果，不一定是脚本问题，而可能是 PX4 Rover 对该 MAVLink setpoint 的支持限制。
#
# 默认轨迹：
# 停止 1s
# 前进 3s
# 前进并带 yaw_rate 转向 3s
# 停止 1s
# 后退并反向 yaw_rate 2s
# 停止
MOTION_PLAN = [
    {
        "name": "initial_stop",
        "duration": 1.0,
        "vx": 0.0,
        "vy": 0.0,
        "yaw_rate_deg_s": -30.0,
    }
]


class RoverOffboardVelocityYawRatePlanner:
    def __init__(self):
        rospy.init_node("rover_offboard_velocity_yawrate_planner", anonymous=False)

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
        self.max_abs_yaw_rate_deg_s = rospy.get_param(
            "~max_abs_yaw_rate_deg_s",
            MAX_ABS_YAW_RATE_DEG_S
        )

        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo("Rover offboard velocity + yaw_rate planner initialized.")
        rospy.loginfo("Setpoint topic: /mavros/setpoint_raw/local")
        rospy.loginfo("rate: %.1f Hz", self.rate_hz)
        rospy.loginfo("auto_set_offboard: %s", str(self.auto_set_offboard))
        rospy.loginfo("auto_arm: %s", str(self.auto_arm))
        rospy.loginfo("max_abs_yaw_rate_deg_s: %.2f", self.max_abs_yaw_rate_deg_s)

    def state_cb(self, msg):
        self.current_state = msg

    @staticmethod
    def clamp(value, low, high):
        return max(low, min(high, value))

    def make_velocity_yawrate_setpoint(self, vx, vy, yaw_rate_deg_s):
        """
        创建速度 + yaw_rate 控制 PositionTarget。

        使用：
        - velocity.x
        - velocity.y
        - yaw_rate

        忽略：
        - position x/y/z
        - velocity.z
        - acceleration
        - yaw

        注意：
        yaw_rate 单位必须是 rad/s。
        这里输入用 deg/s，内部转换为 rad/s。
        """
        vx = self.clamp(float(vx), -self.max_abs_vx, self.max_abs_vx)
        vy = self.clamp(float(vy), -self.max_abs_vy, self.max_abs_vy)

        yaw_rate_deg_s = self.clamp(
            float(yaw_rate_deg_s),
            -self.max_abs_yaw_rate_deg_s,
            self.max_abs_yaw_rate_deg_s
        )
        yaw_rate_rad_s = math.radians(yaw_rate_deg_s)

        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()

        # 本地坐标系速度 setpoint
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        # 关键点：
        # - IGNORE_YAW：忽略偏航角
        # - 不设置 IGNORE_YAW_RATE：启用偏航角速度控制
        sp.type_mask = (
            PositionTarget.IGNORE_PX |
            PositionTarget.IGNORE_PY |
            PositionTarget.IGNORE_PZ |
            PositionTarget.IGNORE_VZ |
            PositionTarget.IGNORE_AFX |
            PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ |
            PositionTarget.IGNORE_YAW
        )

        sp.velocity.x = vx
        sp.velocity.y = vy
        sp.velocity.z = 0.0

        # 不控制 yaw 角，只控制 yaw_rate
        sp.yaw = 0.0
        sp.yaw_rate = yaw_rate_rad_s

        return sp

    def publish_velocity_yawrate_for(
        self,
        vx,
        vy,
        yaw_rate_deg_s,
        duration,
        action_name="unnamed"
    ):
        rospy.loginfo(
            "Action: %s, duration=%.2f s, vx=%.3f m/s, vy=%.3f m/s, yaw_rate=%.2f deg/s",
            action_name,
            duration,
            vx,
            vy,
            yaw_rate_deg_s
        )

        start_time = rospy.Time.now()

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed >= duration:
                break

            sp = self.make_velocity_yawrate_setpoint(
                vx=vx,
                vy=vy,
                yaw_rate_deg_s=yaw_rate_deg_s
            )
            self.setpoint_pub.publish(sp)
            self.rate.sleep()

    def publish_stop(self, duration):
        self.publish_velocity_yawrate_for(
            vx=0.0,
            vy=0.0,
            yaw_rate_deg_s=0.0,
            duration=duration,
            action_name="stop"
        )

    def wait_for_connection(self):
        rospy.loginfo("Waiting for MAVROS connection...")

        while not rospy.is_shutdown() and not self.current_state.connected:
            self.setpoint_pub.publish(
                self.make_velocity_yawrate_setpoint(0.0, 0.0, 0.0)
            )
            self.rate.sleep()

        rospy.loginfo("MAVROS connected.")

    def pre_send_setpoints(self):
        rospy.loginfo(
            "Pre-send zero velocity + zero yaw_rate setpoints for %.2f s before OFFBOARD.",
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
            rospy.loginfo(
                "Arm response: success=%s, result=%s",
                str(resp.success),
                str(resp.result)
            )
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
            yaw_rate_deg_s = float(action.get("yaw_rate_deg_s", 0.0))

            self.publish_velocity_yawrate_for(
                vx=vx,
                vy=vy,
                yaw_rate_deg_s=yaw_rate_deg_s,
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
        rospy.loginfo("Shutdown detected. Sending zero velocity and zero yaw_rate setpoints.")

        try:
            for _ in range(20):
                sp = self.make_velocity_yawrate_setpoint(
                    vx=0.0,
                    vy=0.0,
                    yaw_rate_deg_s=0.0
                )
                self.setpoint_pub.publish(sp)
                rospy.sleep(0.02)
        except Exception:
            pass


if __name__ == "__main__":
    node = RoverOffboardVelocityYawRatePlanner()
    node.run()