#!/usr/bin/env python3
"""Fail unless simulator and driver-compatible MID360 topics carry points."""

import argparse
import sys
import threading

import rospy
from livox_laser_simulation.msg import CustomMsg as SimulationCustomMsg
from livox_ros_driver2.msg import CustomMsg as DriverCustomMsg
from sensor_msgs.msg import PointCloud2


def wait_for_points(topics, timeout):
    messages = {}
    ready = threading.Event()

    def callback(message, topic):
        valid = (
            message.width * message.height > 0 and len(message.data) > 0
            if isinstance(message, PointCloud2)
            else message.point_num > 0 and len(message.points) == message.point_num
        )
        if valid:
            messages[topic] = message
            if len(messages) == len(topics):
                ready.set()

    subscribers = [
        rospy.Subscriber(topic, message_type, callback, callback_args=topic, queue_size=1)
        for topic, message_type in topics.items()
    ]
    ready.wait(timeout)
    for subscriber in subscribers:
        subscriber.unregister()
    missing = sorted(set(topics) - set(messages))
    if missing:
        raise RuntimeError(f"no non-empty, internally consistent cloud on: {', '.join(missing)}")
    return messages


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("validate_mid360_topics", anonymous=True)

    messages = wait_for_points(
        {
            "/sim/livox/lidar_raw": SimulationCustomMsg,
            "/livox/lidar": DriverCustomMsg,
            "/livox/lidar/pointcloud": PointCloud2,
        },
        args.timeout,
    )
    raw = messages["/sim/livox/lidar_raw"]
    adapted = messages["/livox/lidar"]
    pointcloud = messages["/livox/lidar/pointcloud"]
    if any(
        message.header.frame_id != "livox_frame"
        for message in (raw, adapted, pointcloud)
    ):
        raise RuntimeError("MID360 frame_id must be livox_frame")
    pointcloud_count = pointcloud.width * pointcloud.height
    if pointcloud_count != raw.point_num:
        raise RuntimeError("PointCloud2 point count differs from raw MID360 message")
    print(
        f"MID360 OK: raw={raw.point_num} adapted={adapted.point_num} "
        f"pointcloud2={pointcloud_count} frame=livox_frame"
    )


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"MID360 validation failed: {error}", file=sys.stderr)
        sys.exit(1)
