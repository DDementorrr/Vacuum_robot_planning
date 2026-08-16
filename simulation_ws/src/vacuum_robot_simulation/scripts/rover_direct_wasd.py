#!/usr/bin/env python3

import select
import sys
import termios
import time
import tty

import rospy
from geometry_msgs.msg import Twist


class DirectWasdControl:
    def __init__(self):
        rospy.init_node("rover_direct_wasd")
        self.linear_speed = rospy.get_param("~linear_speed", 0.2)
        self.angular_speed = rospy.get_param("~angular_speed", 0.35)
        self.rate_hz = rospy.get_param("~rate", 30.0)
        self.deadman_timeout = rospy.get_param("~deadman_timeout", 0.5)
        self.command_topic = rospy.get_param(
            "~command_topic", "/simulation/rover/cmd_vel"
        )
        self.last_key_time = time.monotonic()
        self.command = Twist()
        self.publisher = rospy.Publisher(self.command_topic, Twist, queue_size=5)

    def stop(self):
        self.command = Twist()

    def handle_key(self, key):
        self.stop()
        if key in ("w", "W"):
            self.command.linear.x = self.linear_speed
        elif key in ("s", "S"):
            self.command.linear.x = -self.linear_speed
        elif key in ("a", "A"):
            self.command.angular.z = self.angular_speed
        elif key in ("d", "D"):
            self.command.angular.z = -self.angular_speed
        elif key in ("q", "Q", "\x1b"):
            return False
        self.last_key_time = time.monotonic()
        return True

    def publish_stop(self):
        self.stop()
        for _ in range(10):
            self.publisher.publish(self.command)
            time.sleep(0.01)

    def run(self):
        if not sys.stdin.isatty():
            raise RuntimeError("WASD control requires an interactive terminal")

        original_settings = termios.tcgetattr(sys.stdin)
        rate = rospy.Rate(self.rate_hz)
        print("Gazebo rover control ready: {}".format(self.command_topic))
        print("Hold W/S: forward/reverse  Hold A/D: turn")
        print("Space: stop  Q/Esc: quit")
        try:
            tty.setcbreak(sys.stdin.fileno())
            while not rospy.is_shutdown():
                readable, _, _ = select.select([sys.stdin], [], [], 0.0)
                if readable and not self.handle_key(sys.stdin.read(1)):
                    break
                if time.monotonic() - self.last_key_time > self.deadman_timeout:
                    self.stop()
                self.publisher.publish(self.command)
                rate.sleep()
        finally:
            self.publish_stop()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, original_settings)


if __name__ == "__main__":
    try:
        DirectWasdControl().run()
    except (rospy.ROSException, RuntimeError) as error:
        rospy.logerr(str(error))
        sys.exit(1)
