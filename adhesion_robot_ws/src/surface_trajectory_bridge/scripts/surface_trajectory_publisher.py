#!/usr/bin/env python3
"""按离散时间发布 surface_trajectory_planner 生成的机体参考轨迹。"""

import csv
import math
from pathlib import Path

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import UInt32
from visualization_msgs.msg import Marker


REQUIRED_FIELDS = {
    "index",
    "x",
    "y",
    "z",
    "qx",
    "qy",
    "qz",
    "qw",
    "time_from_start",
}


def load_trajectory(path):
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        missing = REQUIRED_FIELDS - set(reader.fieldnames or [])
        if missing:
            raise ValueError("轨迹 CSV 缺少字段: {}".format(", ".join(sorted(missing))))
        rows = []
        for row in reader:
            values = {
                name: float(row[name])
                for name in REQUIRED_FIELDS - {"index"}
            }
            values["index"] = int(row["index"])
            if not all(math.isfinite(value) for value in values.values()):
                raise ValueError("轨迹索引 {} 包含非有限值".format(values["index"]))
            rows.append(values)
    if not rows:
        raise ValueError("轨迹 CSV 为空")
    return rows


def make_pose(row, frame_id, stamp):
    message = PoseStamped()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    message.pose.position.x = row["x"]
    message.pose.position.y = row["y"]
    message.pose.position.z = row["z"]
    message.pose.orientation.x = row["qx"]
    message.pose.orientation.y = row["qy"]
    message.pose.orientation.z = row["qz"]
    message.pose.orientation.w = row["qw"]
    return message


def wait_until(target_time):
    while not rospy.is_shutdown():
        remaining = (target_time - rospy.Time.now()).to_sec()
        if remaining <= 0.0:
            return
        rospy.sleep(min(remaining, 0.02))


def main():
    rospy.init_node("surface_trajectory_publisher")
    csv_path = Path(rospy.get_param("~trajectory_csv")).expanduser().resolve()
    frame_id = rospy.get_param("~frame_id", "world")
    loop = bool(rospy.get_param("~loop", False))
    time_scale = float(rospy.get_param("~time_scale", 1.0))
    publish_rate = float(rospy.get_param("~publish_rate", 0.0))
    start_index = int(rospy.get_param("~start_index", 0))
    end_index = int(rospy.get_param("~end_index", -1))
    if time_scale <= 0.0 or publish_rate < 0.0:
        raise ValueError("time_scale 必须大于 0，publish_rate 不能小于 0")

    rows = load_trajectory(csv_path)
    if end_index < 0:
        end_index = len(rows) - 1
    if start_index < 0 or end_index >= len(rows) or start_index > end_index:
        raise ValueError("start_index/end_index 超出轨迹范围")
    rows = rows[start_index : end_index + 1]

    path_publisher = rospy.Publisher("~path", RosPath, queue_size=1, latch=True)
    target_publisher = rospy.Publisher("~target", PoseStamped, queue_size=10)
    index_publisher = rospy.Publisher("~target_index", UInt32, queue_size=10)
    marker_publisher = rospy.Publisher("~marker", Marker, queue_size=1, latch=True)

    path_message = RosPath()
    path_message.header.frame_id = frame_id
    path_message.header.stamp = rospy.Time.now()
    path_message.poses = [
        make_pose(row, frame_id, path_message.header.stamp) for row in rows
    ]
    path_publisher.publish(path_message)
    marker = Marker()
    marker.header = path_message.header
    marker.ns = "surface_trajectory"
    marker.id = 0
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = float(rospy.get_param("~line_width", 0.02))
    marker.color.r = 1.0
    marker.color.g = 0.25
    marker.color.b = 0.05
    marker.color.a = 1.0
    marker.points = [pose.pose.position for pose in path_message.poses]
    marker_publisher.publish(marker)
    rospy.loginfo("已加载 %d 个轨迹点: %s", len(rows), csv_path)

    while not rospy.is_shutdown():
        start_time = rospy.Time.now()
        first_file_time = rows[0]["time_from_start"]
        for offset, row in enumerate(rows):
            if rospy.is_shutdown():
                return
            if publish_rate > 0.0:
                target_seconds = offset / publish_rate
            else:
                target_seconds = (row["time_from_start"] - first_file_time) / time_scale
            wait_until(start_time + rospy.Duration.from_sec(target_seconds))
            stamp = rospy.Time.now()
            target_publisher.publish(make_pose(row, frame_id, stamp))
            index_publisher.publish(UInt32(data=row["index"]))
        if not loop:
            break
        rospy.loginfo("轨迹发布完成，按 loop=true 重新开始")

    rospy.loginfo("轨迹发布完成")
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError) as error:
        rospy.logfatal("轨迹发布器启动失败: %s", error)
        raise SystemExit(1)
