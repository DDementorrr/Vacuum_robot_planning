#include <cmath>
#include <string>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

class OdomToMavros {
 public:
  OdomToMavros() : private_nh_("~") {
    private_nh_.param<std::string>("input_odom_topic", input_topic_, "/aft_mapped_to_init");
    private_nh_.param<std::string>("vision_pose_topic", output_topic_, "/mavros/vision_pose/pose");
    private_nh_.param<std::string>("output_frame_id", output_frame_id_, "world");
    private_nh_.param("correction_roll", correction_roll_, 0.0);
    private_nh_.param("correction_pitch", correction_pitch_, M_PI / 8.0);
    private_nh_.param("correction_yaw", correction_yaw_, M_PI);
    private_nh_.param("rotate_position", rotate_position_, false);

    correction_.setRPY(correction_roll_, correction_pitch_, correction_yaw_);
    correction_.normalize();

    publisher_ = nh_.advertise<geometry_msgs::PoseStamped>(output_topic_, 10);
    subscriber_ = nh_.subscribe(input_topic_, 100, &OdomToMavros::callback, this);
    ROS_INFO_STREAM("Odometry correction RPY: [" << correction_roll_ << ", "
                    << correction_pitch_ << ", " << correction_yaw_ << "] rad");
  }

 private:
  void callback(const nav_msgs::Odometry::ConstPtr& input) {
    geometry_msgs::PoseStamped output;
    output.header.stamp = input->header.stamp.isZero() ? ros::Time::now() : input->header.stamp;
    output.header.frame_id = output_frame_id_;

    tf2::Vector3 position(input->pose.pose.position.x,
                          input->pose.pose.position.y,
                          input->pose.pose.position.z);
    if (rotate_position_) {
      position = tf2::Matrix3x3(correction_) * position;
    }
    output.pose.position.x = position.x();
    output.pose.position.y = position.y();
    output.pose.position.z = position.z();

    tf2::Quaternion input_orientation;
    tf2::fromMsg(input->pose.pose.orientation, input_orientation);
    tf2::Quaternion output_orientation = correction_ * input_orientation;
    output_orientation.normalize();
    output.pose.orientation = tf2::toMsg(output_orientation);
    publisher_.publish(output);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Publisher publisher_;
  ros::Subscriber subscriber_;
  std::string input_topic_;
  std::string output_topic_;
  std::string output_frame_id_;
  double correction_roll_;
  double correction_pitch_;
  double correction_yaw_;
  bool rotate_position_;
  tf2::Quaternion correction_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "odom_to_mavros");
  OdomToMavros converter;
  ros::spin();
  return 0;
}
