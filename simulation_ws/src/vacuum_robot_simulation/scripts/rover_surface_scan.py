#!/usr/bin/env python3
"""以连续速度手操或定时扫描曲面，不指定世界高度或姿态。"""
import argparse
import math
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--speed", type=float, default=0.08)
    parser.add_argument("--turn-rate", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--settle", type=float, default=15.0)
    args = parser.parse_args(rospy.myargv()[1:])
    if not all(map(math.isfinite, vars(args).values())) or abs(args.speed)>0.3 or abs(args.turn_rate)>0.6 or args.duration<=0 or args.settle<0:
        parser.error("参数必须有限；速度上限 0.3 m/s，角速度上限 0.6 rad/s，时长为正")
    rospy.init_node("rover_surface_scan")
    contact = [False, rospy.Time(0)]
    def callback(msg):
        contact[:] = [msg.data, rospy.Time.now()]
    rospy.Subscriber("/simulation/rover_surface/contact_valid", Bool, callback, queue_size=1)
    publisher = rospy.Publisher("/simulation/rover_surface/cmd_vel", Twist, queue_size=1)
    rospy.on_shutdown(lambda: publisher.publish(Twist()))
    rospy.sleep(args.settle)
    start = rospy.Time.now()
    rate = rospy.Rate(20)
    while not rospy.is_shutdown() and (rospy.Time.now()-start).to_sec()<args.duration:
        if not contact[0] or (rospy.Time.now()-contact[1]).to_sec()>0.5:
            rospy.logerr("曲面接触失效，停止扫描")
            break
        command = Twist(); command.linear.x = args.speed; command.angular.z = args.turn_rate
        publisher.publish(command)
        rate.sleep()
    publisher.publish(Twist())


if __name__ == "__main__":
    main()
