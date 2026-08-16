#!/usr/bin/env python3

import select
import sys
import termios
import time
import tty

import rospy
from mavros_msgs.msg import ManualControl, State
from mavros_msgs.srv import CommandBool, SetMode


class RoverWasdControl:
    def __init__(self):
        rospy.init_node("rover_wasd_control")
        self.state = State()
        self.last_key_time = time.monotonic()

        self.rate_hz = rospy.get_param("~rate", 50.0)
        self.throttle_offset = rospy.get_param("~throttle_offset", 100)
        self.steering_offset = rospy.get_param("~steering_offset", 180)
        self.deadman_timeout = rospy.get_param("~deadman_timeout", 1.0)
        self.auto_arm = rospy.get_param("~auto_arm", True)
        self.disarm_on_exit = rospy.get_param("~disarm_on_exit", True)

        self.throttle = 0.0
        self.steering = 0.0
        self.publisher = rospy.Publisher(
            "/mavros/manual_control/send", ManualControl, queue_size=10
        )
        rospy.Subscriber("/mavros/state", State, self.state_callback, queue_size=10)
        self.arm_service = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_service = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    def state_callback(self, message):
        self.state = message

    def make_message(self):
        message = ManualControl()
        message.header.stamp = rospy.Time.now()
        message.x = 0.0
        message.y = 1000.0 * max(-1.0, min(1.0, self.steering))
        message.z = 1000.0 * max(0.0, min(1.0, 0.5 + self.throttle))
        message.r = 0.0
        message.buttons = 0
        return message

    def publish(self):
        self.publisher.publish(self.make_message())

    def wait_for_connection(self):
        deadline = time.monotonic() + 30.0
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown() and not self.state.connected:
            self.publish()
            if time.monotonic() >= deadline:
                raise RuntimeError("MAVROS did not connect to PX4 within 30 seconds")
            rate.sleep()

    def prepare_px4(self):
        rospy.wait_for_service("/mavros/cmd/arming", timeout=10.0)
        rospy.wait_for_service("/mavros/set_mode", timeout=10.0)
        rate = rospy.Rate(self.rate_hz)

        for _ in range(int(self.rate_hz)):
            self.publish()
            rate.sleep()

        response = self.mode_service(base_mode=0, custom_mode="MANUAL")
        if not response.mode_sent:
            raise RuntimeError("PX4 rejected MANUAL mode")

        deadline = time.monotonic() + 5.0
        while not rospy.is_shutdown() and self.state.mode != "MANUAL":
            self.publish()
            if time.monotonic() >= deadline:
                raise RuntimeError("PX4 did not enter MANUAL mode within 5 seconds")
            rate.sleep()

        if self.auto_arm:
            for _ in range(5):
                self.publish()
                if self.arm_service(value=True).success:
                    print("PX4 mode=MANUAL armed=true")
                    return
                for _ in range(max(1, int(self.rate_hz * 0.5))):
                    self.publish()
                    rate.sleep()
            raise RuntimeError("PX4 rejected arming request after 5 attempts")

    def stop(self):
        self.throttle = 0.0
        self.steering = 0.0

    def handle_key(self, key):
        if key in ("w", "W"):
            self.throttle = self.throttle_offset / 500.0
            self.steering = 0.0
        elif key in ("s", "S"):
            self.throttle = -self.throttle_offset / 500.0
            self.steering = 0.0
        elif key in ("a", "A"):
            self.throttle = 0.0
            self.steering = -self.steering_offset / 500.0
        elif key in ("d", "D"):
            self.throttle = 0.0
            self.steering = self.steering_offset / 500.0
        elif key == " ":
            self.stop()
        elif key in ("x", "X"):
            self.stop()
            self.arm_service(value=False)
        elif key in ("q", "Q", "\x1b"):
            return False
        else:
            self.stop()

        self.last_key_time = time.monotonic()
        return True

    def finish(self):
        self.stop()
        for _ in range(10):
            self.publish()
            time.sleep(0.01)
        if self.disarm_on_exit and self.state.connected:
            try:
                self.arm_service(value=False)
            except rospy.ServiceException:
                pass

    def run(self):
        if not sys.stdin.isatty():
            raise RuntimeError("WASD control requires an interactive terminal")

        self.wait_for_connection()
        self.prepare_px4()
        print("PX4 MAVLink manual control ready")
        print("Hold W/S: forward/reverse  Hold A/D: turn")
        print("Space: stop  X: disarm  Q/Esc: quit")

        original_settings = termios.tcgetattr(sys.stdin)
        rate = rospy.Rate(self.rate_hz)
        try:
            tty.setcbreak(sys.stdin.fileno())
            while not rospy.is_shutdown():
                readable, _, _ = select.select([sys.stdin], [], [], 0.0)
                if readable and not self.handle_key(sys.stdin.read(1)):
                    break
                if time.monotonic() - self.last_key_time > self.deadman_timeout:
                    self.stop()
                self.publish()
                rate.sleep()
        finally:
            self.finish()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, original_settings)


if __name__ == "__main__":
    try:
        RoverWasdControl().run()
    except (rospy.ROSException, rospy.ServiceException, RuntimeError) as error:
        rospy.logerr(str(error))
        sys.exit(1)
