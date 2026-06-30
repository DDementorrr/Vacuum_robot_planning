#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from mavros_msgs.msg import OverrideRCIn


# ============================================================
# 用户配置区：主要改这里
# ============================================================

# 你已经测出来的 RC 通道数组下标
STEERING_CH_IDX = 0    # channel[0]：左转/右转
THROTTLE_CH_IDX = 2    # channel[2]：后退/前进

# 你实测的 PWM 范围
PWM_NEUTRAL = 1494

STEERING_LEFT_PWM = 1044
STEERING_RIGHT_PWM = 1944

THROTTLE_BACKWARD_PWM = 1044
THROTTLE_FORWARD_PWM = 1944

# 为了安全，第一次不要直接用 1944，先用较小偏移测试
# 例如 1494 -> 1594 是较慢前进，1494 -> 1694 稍快
TEST_FORWARD_PWM = 1944
TEST_BACKWARD_PWM = 1044
TEST_LEFT_PWM = 1944
TEST_RIGHT_PWM = 1044

# 发布频率，建议 20Hz 或更高
PUBLISH_RATE_HZ = 50.0

# 程序结束时是否释放 RC override
# True：最后发 CHAN_RELEASE，把控制权还给真实遥控器
# False：最后保持中位一段时间但不释放
RELEASE_AFTER_FINISH = True


# ============================================================
# 运动设置区：暂时默认前进一段时间，后续可以扩展开环轨迹
# ============================================================

# 每个动作格式：
# {
#     "name": "动作名称",
#     "duration": 持续时间，单位 s,
#     "throttle_pwm": 前后运动 PWM,
#     "steering_pwm": 转向 PWM,
# }
#
# 注意：
# throttle_pwm > 1494：前进
# throttle_pwm < 1494：后退
# steering_pwm  < 1494：左转
# steering_pwm  > 1494：右转
#
# 默认动作：停止 1s -> 慢速前进 3s -> 停止 1s
MOTION_PLAN = [
    {
        "name": "initial_stop",
        "duration": 1.0,
        "throttle_pwm": PWM_NEUTRAL,
        "steering_pwm": PWM_NEUTRAL,
    },
    {
        "name": "forward",
        "duration": 10.0,
        "throttle_pwm": TEST_FORWARD_PWM,
        "steering_pwm": PWM_NEUTRAL,
    },
    {
        "name": "final_stop",
        "duration": 1.0,
        "throttle_pwm": PWM_NEUTRAL,
        "steering_pwm": PWM_NEUTRAL,
    },
]


class RoverRCOverrideTester:
    def __init__(self):
        rospy.init_node("rover_rc_override_tester", anonymous=False)

        self.pub = rospy.Publisher(
            "/mavros/rc/override",
            OverrideRCIn,
            queue_size=10
        )

        self.rate_hz = rospy.get_param("~rate", PUBLISH_RATE_HZ)
        self.rate = rospy.Rate(self.rate_hz)

        self.steering_ch_idx = rospy.get_param("~steering_ch_idx", STEERING_CH_IDX)
        self.throttle_ch_idx = rospy.get_param("~throttle_ch_idx", THROTTLE_CH_IDX)

        self.pwm_neutral = rospy.get_param("~neutral", PWM_NEUTRAL)

        self.release_after_finish = rospy.get_param(
            "~release_after_finish",
            RELEASE_AFTER_FINISH
        )

        # 根据当前 mavros_msgs/OverrideRCIn 消息定义自动获取通道数量
        # Noetic 常见是 18 个通道，旧版本可能是 8 个通道
        tmp_msg = OverrideRCIn()
        self.num_channels = len(tmp_msg.channels)

        if self.num_channels <= max(self.steering_ch_idx, self.throttle_ch_idx):
            raise RuntimeError(
                "OverrideRCIn only has {} channels, but steering_ch_idx={}, "
                "throttle_ch_idx={}".format(
                    self.num_channels,
                    self.steering_ch_idx,
                    self.throttle_ch_idx
                )
            )

        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo("Rover RC override tester initialized.")
        rospy.loginfo("Override topic: /mavros/rc/override")
        rospy.loginfo("num_channels: %d", self.num_channels)
        rospy.loginfo("steering_ch_idx: %d", self.steering_ch_idx)
        rospy.loginfo("throttle_ch_idx: %d", self.throttle_ch_idx)
        rospy.loginfo("neutral pwm: %d", self.pwm_neutral)

    @staticmethod
    def clamp_pwm(pwm):
        return int(max(900, min(2100, pwm)))

    def make_override_msg(self, throttle_pwm, steering_pwm):
        """
        只覆盖 throttle 和 steering 两个通道。
        其他通道全部保持 NOCHANGE，避免影响模式通道、解锁通道等。
        """
        msg = OverrideRCIn()

        # 65535: keep channel unchanged
        msg.channels = [OverrideRCIn.CHAN_NOCHANGE] * self.num_channels

        msg.channels[self.throttle_ch_idx] = self.clamp_pwm(throttle_pwm)
        msg.channels[self.steering_ch_idx] = self.clamp_pwm(steering_pwm)

        return msg

    def make_release_msg(self):
        """
        0: release channel back to real RC.
        """
        msg = OverrideRCIn()
        msg.channels = [OverrideRCIn.CHAN_RELEASE] * self.num_channels
        return msg

    def publish_stop(self, duration=1.0):
        """
        发送中位值，让小车停止。
        """
        rospy.loginfo("Publish neutral stop for %.2f s", duration)

        start_time = rospy.Time.now()
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed >= duration:
                break

            msg = self.make_override_msg(
                throttle_pwm=self.pwm_neutral,
                steering_pwm=self.pwm_neutral
            )
            self.pub.publish(msg)
            self.rate.sleep()

    def release_override(self, duration=1.0):
        """
        释放 RC override，把控制权还给真实遥控器。
        """
        rospy.loginfo("Release RC override for %.2f s", duration)

        start_time = rospy.Time.now()
        release_msg = self.make_release_msg()

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed >= duration:
                break

            self.pub.publish(release_msg)
            self.rate.sleep()

    def run_action(self, action):
        name = action.get("name", "unnamed")
        duration = float(action.get("duration", 0.0))
        throttle_pwm = int(action.get("throttle_pwm", self.pwm_neutral))
        steering_pwm = int(action.get("steering_pwm", self.pwm_neutral))

        rospy.loginfo(
            "Action: %s, duration=%.2f s, throttle_pwm=%d, steering_pwm=%d",
            name,
            duration,
            throttle_pwm,
            steering_pwm
        )

        start_time = rospy.Time.now()

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed >= duration:
                break

            msg = self.make_override_msg(
                throttle_pwm=throttle_pwm,
                steering_pwm=steering_pwm
            )
            self.pub.publish(msg)
            self.rate.sleep()

    def run_motion_plan(self, motion_plan):
        rospy.loginfo("Start motion plan. Total actions: %d", len(motion_plan))

        # 等待 publisher 注册，避免刚启动时第一批消息丢失
        rospy.sleep(0.5)

        try:
            for action in motion_plan:
                if rospy.is_shutdown():
                    break
                self.run_action(action)

            # 结束后先明确发一段停止
            self.publish_stop(duration=1.0)

            if self.release_after_finish:
                self.release_override(duration=1.0)

            rospy.loginfo("Motion plan finished.")

        except KeyboardInterrupt:
            rospy.logwarn("KeyboardInterrupt received.")

        finally:
            # 无论正常结束还是异常退出，都先发停止，再释放
            try:
                self.publish_stop(duration=0.5)
                if self.release_after_finish:
                    self.release_override(duration=0.5)
            except Exception as e:
                rospy.logwarn("Failed to publish safe stop/release: %s", str(e))

    def on_shutdown(self):
        rospy.loginfo("Shutdown detected. Sending neutral and release.")

        try:
            stop_msg = self.make_override_msg(
                throttle_pwm=self.pwm_neutral,
                steering_pwm=self.pwm_neutral
            )
            release_msg = self.make_release_msg()

            for _ in range(10):
                self.pub.publish(stop_msg)
                rospy.sleep(0.02)

            if self.release_after_finish:
                for _ in range(10):
                    self.pub.publish(release_msg)
                    rospy.sleep(0.02)

        except Exception:
            pass


if __name__ == "__main__":
    tester = RoverRCOverrideTester()
    tester.run_motion_plan(MOTION_PLAN)