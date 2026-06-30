#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <Eigen/Eigen>
 
 
Eigen::Vector3d p_mav;
Eigen::Quaterniond q_mav;
 
ros::Publisher pose_pub;
 
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

void odom_callback(const nav_msgs::Odometry::ConstPtr &msg)
{
    geometry_msgs::PoseStamped vision;
    vision.header.frame_id = "world";

    // ---- 位置直接复制 ----
    vision.pose.position.x = msg->pose.pose.position.x;
    vision.pose.position.y = msg->pose.pose.position.y;
    vision.pose.position.z = msg->pose.pose.position.z;

    // ---- 姿态：先绕Z轴旋转180°，再绕X轴向下旋转22.5° ----
    tf2::Quaternion q_orig, q_z, q_x, q_rot, q_final;

    // 从 msg 获取原始四元数
    tf2::fromMsg(msg->pose.pose.orientation, q_orig);

    // 绕Z轴旋转180° (yaw = π)
    q_z.setRPY(0, 0, M_PI);

    // 绕Y轴向下旋转22.5° (roll = π/8)
    q_x.setRPY(0, M_PI/8, 0);

    // 先执行Z，再执行Y
    q_rot = q_z * q_x;

    // 应用复合旋转到原始姿态
    q_final = q_rot * q_orig;
    q_final.normalize();

    // 转回 geometry_msgs::Quaternion
    vision.pose.orientation = tf2::toMsg(q_final);

    // ---- 发布 ----
    vision.header.stamp = ros::Time::now();
    pose_pub.publish(vision);

    // ---- 调试输出 ----
    // ROS_INFO("pos: [%.3f, %.3f, %.3f]", 
    //     vision.pose.position.x,
    //     vision.pose.position.y,
    //     vision.pose.position.z);
}
 
 
int main(int argc, char **argv)
{
    ros::init(argc, argv, "odom_to_mavros");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
 
    std::string input_odom_topic;
    std::string vision_pose_topic;
    pnh.param<std::string>("input_odom_topic", input_odom_topic, "/aft_mapped_to_init");
    pnh.param<std::string>("vision_pose_topic", vision_pose_topic, "/mavros/vision_pose/pose");

    ros::Subscriber slam_sub = nh.subscribe<nav_msgs::Odometry>(input_odom_topic, 100, odom_callback);

    pose_pub = nh.advertise<geometry_msgs::PoseStamped>(vision_pose_topic, 10);
    
    // while(ros::ok())
    ros::spin();

 
    return 0;
}

