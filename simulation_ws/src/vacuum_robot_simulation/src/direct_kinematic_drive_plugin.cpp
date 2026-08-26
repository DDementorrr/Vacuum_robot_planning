#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>

namespace gazebo {

class DirectKinematicDrivePlugin : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = std::move(model);
    world_ = model_->GetWorld();
    command_topic_ = sdf->HasElement("command_topic")
                         ? sdf->Get<std::string>("command_topic")
                         : "/simulation/rover/cmd_vel";
    odometry_topic_ = sdf->HasElement("odometry_topic")
                          ? sdf->Get<std::string>("odometry_topic")
                          : "/simulation/rover/odom";
    odometry_frame_ = sdf->HasElement("odometry_frame")
                          ? sdf->Get<std::string>("odometry_frame")
                          : "odom";
    base_frame_ = sdf->HasElement("base_frame")
                      ? sdf->Get<std::string>("base_frame")
                      : "base_link";
    command_timeout_ = sdf->HasElement("command_timeout")
                           ? sdf->Get<double>("command_timeout")
                         : 0.5;
    pose_command_topic_ = sdf->HasElement("pose_command_topic")
                              ? sdf->Get<std::string>("pose_command_topic")
                              : "/simulation/rover/pose_cmd";
    pose_command_timeout_ = sdf->HasElement("pose_command_timeout")
                                ? sdf->Get<double>("pose_command_timeout")
                                : 1.0;
    pose_command_enabled_ = !sdf->HasElement("pose_command_enabled") ||
                            sdf->Get<bool>("pose_command_enabled");
    odometry_rate_ = sdf->HasElement("odometry_rate")
                         ? sdf->Get<double>("odometry_rate")
                         : 50.0;
    publish_period_ = odometry_rate_ > 0.0 ? 1.0 / odometry_rate_ : 0.0;

    if (!ros::isInitialized()) {
      gzerr << "[direct_kinematic_drive] ROS is not initialized\n";
      return;
    }
    ros_node_.reset(new ros::NodeHandle());
    ros::SubscribeOptions options = ros::SubscribeOptions::create<geometry_msgs::Twist>(
        command_topic_, 5,
        boost::bind(&DirectKinematicDrivePlugin::commandCallback, this, _1),
        ros::VoidPtr(), &callback_queue_);
    command_subscriber_ = ros_node_->subscribe(options);
    if (pose_command_enabled_) {
      ros::SubscribeOptions pose_options =
          ros::SubscribeOptions::create<geometry_msgs::PoseStamped>(
              pose_command_topic_, 5,
              boost::bind(&DirectKinematicDrivePlugin::poseCallback, this, _1),
              ros::VoidPtr(), &callback_queue_);
      pose_subscriber_ = ros_node_->subscribe(pose_options);
    }
    odometry_publisher_ = ros_node_->advertise<nav_msgs::Odometry>(odometry_topic_, 10);

    pose_ = model_->WorldPose();
    const ignition::math::Vector3d rpy = pose_.Rot().Euler();
    roll_ = rpy.X();
    pitch_ = rpy.Y();
    yaw_ = rpy.Z();
    last_update_time_ = world_->SimTime();
    last_command_time_ = last_update_time_;
    last_publish_time_ = last_update_time_;
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&DirectKinematicDrivePlugin::onUpdate, this, std::placeholders::_1));
    gzmsg << "[direct_kinematic_drive] " << command_topic_ << " and "
          << pose_command_topic_ << " -> " << model_->GetName()
          << "; position mode ignores contact dynamics\n";
  }

 private:
  void commandCallback(const geometry_msgs::Twist::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    linear_velocity_ = message->linear.x;
    angular_velocity_ = message->angular.z;
    last_command_time_ = world_->SimTime();
  }

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    pose_command_.Pos().Set(message->pose.position.x, message->pose.position.y,
                             message->pose.position.z);
    pose_command_.Rot().Set(message->pose.orientation.w, message->pose.orientation.x,
                             message->pose.orientation.y, message->pose.orientation.z);
    pose_command_received_ = true;
    last_pose_command_time_ = world_->SimTime();
  }

  void onUpdate(const common::UpdateInfo& info) {
    callback_queue_.callAvailable(ros::WallDuration(0.0));
    const double dt = (info.simTime - last_update_time_).Double();
    if (dt <= 0.0 || dt > 0.1) {
      last_update_time_ = info.simTime;
      return;
    }

    double linear = 0.0;
    double angular = 0.0;
    bool use_pose = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      use_pose = pose_command_enabled_ && pose_command_received_ &&
                 (info.simTime - last_pose_command_time_).Double() <=
                     pose_command_timeout_;
      if (!use_pose && (info.simTime - last_command_time_).Double() <= command_timeout_) {
        linear = linear_velocity_;
        angular = angular_velocity_;
      }
    }
    if (use_pose) {
      std::lock_guard<std::mutex> lock(command_mutex_);
      pose_ = pose_command_;
    } else {
      yaw_ += angular * dt;
      pose_.Pos().X() += linear * std::cos(yaw_) * dt;
      pose_.Pos().Y() += linear * std::sin(yaw_) * dt;
      pose_.Rot() = ignition::math::Quaterniond(roll_, pitch_, yaw_);
    }
    model_->SetWorldPose(pose_);
    model_->SetLinearVel(ignition::math::Vector3d::Zero);
    model_->SetAngularVel(ignition::math::Vector3d::Zero);

    if (publish_period_ <= 0.0 ||
        (info.simTime - last_publish_time_).Double() >= publish_period_) {
      publishOdometry(info.simTime, linear, angular);
      last_publish_time_ = info.simTime;
    }
    last_update_time_ = info.simTime;
  }

  void publishOdometry(const common::Time& simulation_time, double linear, double angular) {
    nav_msgs::Odometry message;
    message.header.stamp = ros::Time(simulation_time.sec, simulation_time.nsec);
    message.header.frame_id = odometry_frame_;
    message.child_frame_id = base_frame_;
    message.pose.pose.position.x = pose_.Pos().X();
    message.pose.pose.position.y = pose_.Pos().Y();
    message.pose.pose.position.z = pose_.Pos().Z();
    message.pose.pose.orientation.x = pose_.Rot().X();
    message.pose.pose.orientation.y = pose_.Rot().Y();
    message.pose.pose.orientation.z = pose_.Rot().Z();
    message.pose.pose.orientation.w = pose_.Rot().W();
    message.twist.twist.linear.x = linear;
    message.twist.twist.angular.z = angular;
    odometry_publisher_.publish(message);

    geometry_msgs::TransformStamped transform;
    transform.header = message.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = pose_.Pos().X();
    transform.transform.translation.y = pose_.Pos().Y();
    transform.transform.translation.z = pose_.Pos().Z();
    transform.transform.rotation = message.pose.pose.orientation;
    transform_broadcaster_.sendTransform(transform);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ros::NodeHandle> ros_node_;
  ros::Subscriber command_subscriber_;
  ros::Subscriber pose_subscriber_;
  ros::Publisher odometry_publisher_;
  ros::CallbackQueue callback_queue_;
  tf::TransformBroadcaster transform_broadcaster_;
  std::mutex command_mutex_;
  ignition::math::Pose3d pose_;
  common::Time last_update_time_;
  common::Time last_command_time_;
  common::Time last_publish_time_;
  std::string command_topic_;
  std::string pose_command_topic_;
  std::string odometry_topic_;
  std::string odometry_frame_;
  std::string base_frame_;
  double linear_velocity_{0.0};
  double angular_velocity_{0.0};
  double command_timeout_{0.5};
  double pose_command_timeout_{1.0};
  double odometry_rate_{50.0};
  double publish_period_{0.02};
  double roll_{0.0};
  double pitch_{0.0};
  double yaw_{0.0};
  bool pose_command_enabled_{true};
  bool pose_command_received_{false};
  ignition::math::Pose3d pose_command_;
  common::Time last_pose_command_time_;
};

GZ_REGISTER_MODEL_PLUGIN(DirectKinematicDrivePlugin)

}  // namespace gazebo
