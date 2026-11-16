#!/usr/bin/env python3
"""记录全周贴附、IMU 有限性与独立真值误差；只用于仿真验收。"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String, UInt32
from tf.transformations import quaternion_matrix


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--duration", type=float, default=90)
    parser.add_argument("--speed", type=float, default=0.25)
    parser.add_argument("--drive", action="store_true")
    parser.add_argument("--require-lio", action="store_true")
    parser.add_argument("--max-rmse", type=float, default=0.3)
    parser.add_argument("--wall-timeout", type=float, default=900)
    parser.add_argument("--min-coverage", type=float, default=0.0)
    parser.add_argument("--trajectory-csv", type=Path)
    parser.add_argument("--path-translation", type=float, nargs=3, default=[0,0,0])
    parser.add_argument("--require-completed", action="store_true")
    args = parser.parse_args(rospy.myargv()[1:])
    if args.require_completed and (args.drive or not args.trajectory_csv):
        parser.error("完成跟踪验收需提供轨迹且不得使用 --drive")
    if not all(math.isfinite(v) and v > 0 for v in (args.duration,args.wall_timeout,args.max_rmse)):
        parser.error("时间和误差阈值必须为有限正数")
    root = Path(args.output); root.mkdir(parents=True, exist_ok=False)
    rospy.init_node("validate_surface_lio")
    truth, estimates, imu = [], [], []
    contact, ready = [True], [False]
    completed, progress, quality = [False], [0], []
    rospy.Subscriber("/surface_tracker/status", String, lambda msg: completed.__setitem__(0,completed[0] or msg.data == "completed"), queue_size=10)
    rospy.Subscriber("/surface_tracker/index", UInt32, lambda msg: progress.__setitem__(0,msg.data), queue_size=10)
    def row(msg):
        p = msg.pose.pose
        return [msg.header.stamp.to_sec(), p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
    rospy.Subscriber("/simulation/rover_surface/odom", Odometry, lambda msg: truth.append(row(msg)), queue_size=100)
    rospy.Subscriber("/localization/odom", Odometry, lambda msg: estimates.append(row(msg)), queue_size=100)
    def on_quality(msg):
        ready[0] = msg.data
        quality.append(msg.data)
    rospy.Subscriber("/localization/valid", Bool, on_quality, queue_size=10)
    rospy.Subscriber("/simulation/rover_surface/contact_valid", Bool, lambda msg: contact.append(msg.data), queue_size=10)
    def on_imu(msg):
        imu.append([msg.header.stamp.to_sec(),msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z,msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z])
    rospy.Subscriber("/livox/imu", Imu, on_imu, queue_size=100)
    pub = rospy.Publisher("/simulation/rover_surface/cmd_vel", Twist, queue_size=1)
    rospy.on_shutdown(lambda: pub.publish(Twist()) if args.drive else None)
    deadline = time.monotonic()+60
    while not rospy.is_shutdown() and (not truth or (args.require_lio and not ready[0])) and time.monotonic()<deadline:
        time.sleep(0.1)
    if not truth or (args.require_lio and not ready[0]):
        raise RuntimeError("仿真或 LIO 未就绪")
    start = rospy.Time.now(); deadline = time.monotonic()+args.wall_timeout
    rate = rospy.Rate(20)
    while not rospy.is_shutdown() and (rospy.Time.now()-start).to_sec()<args.duration and time.monotonic()<deadline:
        if args.require_completed and completed[0]:
            break
        if args.drive:
            msg = Twist(); msg.linear.x = args.speed if contact[-1] else 0
            pub.publish(msg)
        rate.sleep()
    if args.drive:
        pub.publish(Twist()); rospy.sleep(3.0)
    # Preserve observations before optional derived statistics can fail.
    for name, rows in (("truth",truth),("lio",estimates),("imu",imu)):
        with (root/(name+".csv")).open("w",newline="") as stream:
            csv.writer(stream).writerows(rows)
    t = np.array(truth); e = np.array(estimates); m = np.array(imu)
    angles = np.unwrap(np.arctan2(t[:,3]-4.0,t[:,2]))
    normals = np.array([quaternion_matrix(q)[:3,2] for q in t[:,4:]])
    errors, attitude_errors = [], []
    for est in e:
        nearest = int(np.argmin(abs(t[:,0]-est[0])))
        if abs(t[nearest,0]-est[0])<0.03:
            errors.append(np.linalg.norm(t[nearest,1:4]-est[1:4]))
            relative = quaternion_matrix(t[nearest,4:])[:3,:3].T @ quaternion_matrix(est[4:])[:3,:3]
            attitude_errors.append(math.acos(np.clip((np.trace(relative)-1)/2,-1,1)))
    report = dict(truth_count=len(t), lio_count=len(e), imu_count=len(m),
                  imu_finite=bool(np.isfinite(m).all()), contact_valid=all(contact),
                  angular_coverage_rad=float(np.ptp(angles)), normal_z_min=float(normals[:,2].min()),
                  normal_z_max=float(normals[:,2].max()), matched_poses=len(errors),
                  position_rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
                  position_max_m=float(max(errors)) if errors else None,
                  attitude_rmse_rad=float(np.sqrt(np.mean(np.square(attitude_errors)))) if attitude_errors else None,
                  duration_sim_s=(rospy.Time.now()-start).to_sec(),
                  localization_valid_fraction=float(np.mean(quality)) if quality else 0.0,
                  tracker_completed=completed[0], tracker_last_index=progress[0])
    if args.trajectory_csv:
        with args.trajectory_csv.open(newline="") as stream:
            reference=np.array([[float(row[k]) for k in ("x","y","z")] for row in csv.DictReader(stream)])
        reference += args.path_translation
        distances=np.concatenate([np.sqrt(np.min(np.sum((chunk[:,None,1:4]-reference[None,:,:])**2,axis=2),axis=1))
                                  for chunk in np.array_split(t,max(1,int(np.ceil(len(t)/128))))])
        report.update(truth_path_rmse_m=float(np.sqrt(np.mean(distances**2))),
                      truth_path_max_m=float(distances.max()), trajectory_point_count=len(reference))
    with (root/"metrics.json").open("w") as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2),flush=True)
    if (not report["imu_finite"] or not report["contact_valid"] or report["angular_coverage_rad"] < args.min_coverage
            or (args.require_completed and not completed[0])
            or (args.require_lio and (not errors or report["position_rmse_m"] > args.max_rmse or len(e) < 0.05*len(t)))):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
