#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <ignition/math/Matrix3.hh>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <tf/transform_broadcaster.h>

namespace gazebo {
class SurfaceFollowingPlugin : public ModelPlugin {
  using V = ignition::math::Vector3d;
  using Q = ignition::math::Quaterniond;
  using P = ignition::math::Pose3d;
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    world_ = model->GetWorld();
    if (!ros::isInitialized()) { gzerr << "surface_following requires ROS\n"; return; }
    entity_ = sdf->HasElement("surface_entity") ? sdf->Get<std::string>("surface_entity") : "wind_turbine_blade";
    clearance_ = sdf->HasElement("surface_clearance") ? sdf->Get<double>("surface_clearance") : 0.052;
    radius_ = sdf->HasElement("sample_radius") ? sdf->Get<double>("sample_radius") : 0.06;
    ray_ = boost::dynamic_pointer_cast<physics::RayShape>(world_->Physics()->CreateShape("ray", physics::CollisionPtr()));
    ray_->Init();
    // This is an explicit ideal adhesion plant, not a contact-force solver.
    model_->SetStatic(true);
    for (const auto& link : model_->GetLinks()) {
      for (const auto& collision : link->GetCollisions()) self_.push_back(collision);
    }
    node_.reset(new ros::NodeHandle());
    node_->setCallbackQueue(&queue_);
    command_sub_ = node_->subscribe("/simulation/rover_surface/cmd_vel", 1, &SurfaceFollowingPlugin::command, this);
    odom_pub_ = node_->advertise<nav_msgs::Odometry>("/simulation/rover_surface/odom", 2);
    imu_pub_ = node_->advertise<sensor_msgs::Imu>("/livox/imu", 20);
    contact_pub_ = node_->advertise<std_msgs::Bool>("/simulation/rover_surface/contact_valid", 1, true);
    normal_pub_ = node_->advertise<geometry_msgs::Vector3Stamped>("/simulation/rover_surface/normal", 1);
    heading_pub_ = node_->advertise<geometry_msgs::Vector3Stamped>("/simulation/rover_surface/heading", 1);
    turn_pub_ = node_->advertise<std_msgs::Float64>("/simulation/rover_surface/integrated_turn", 1);
    initial_pub_ = node_->advertise<geometry_msgs::PoseStamped>("/simulation/surface_initial_pose", 1, true);
    last_time_ = last_command_ = world_->SimTime();
    pose_ = model_->WorldPose();
    normal_ = pose_.Rot().RotateVector(V::UnitZ);
    heading_ = pose_.Rot().RotateVector(V::UnitX);
    update_ = event::Events::ConnectWorldUpdateBegin(std::bind(&SurfaceFollowingPlugin::step, this, std::placeholders::_1));
  }
 private:
  void command(const geometry_msgs::Twist::ConstPtr& msg) {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) return;
    command_ = *msg;
    command_.linear.x = std::max(-0.3, std::min(0.3, command_.linear.x));
    command_.angular.z = std::max(-0.6, std::min(0.6, command_.angular.z));
    last_command_ = world_->SimTime();
  }
  bool hit(const V& guess, const V& n, V& point) {
    V start = guess + n * 0.5;
    const V end = guess - n * 0.8;
    for (int i = 0; i < 24; ++i) {
      ray_->SetPoints(start, end); ray_->Update();
      double distance; std::string entity;
      ray_->GetIntersection(distance, entity);
      if (entity.empty() || !std::isfinite(distance) || distance < 0 || distance > (end-start).Length()) return false;
      point = start - n * distance;
      if (entity.find(entity_) != std::string::npos) return true;
      if (entity.find(model_->GetName()) == std::string::npos) return false;
      start = point - n * 0.01;
    }
    return false;
  }
  bool sample(const V& guess, const V& previous_normal, const V& forward, V& contact, V& normal) {
    const V right = previous_normal.Cross(forward).Normalized();
    V xp, xm, yp, ym;
    bool ok = hit(guess, previous_normal, contact) &&
        hit(guess + forward*radius_, previous_normal, xp) &&
        hit(guess - forward*radius_, previous_normal, xm) &&
        hit(guess + right*radius_, previous_normal, yp) &&
        hit(guess - right*radius_, previous_normal, ym);
    if (!ok) return false;
    normal = (xp-xm).Cross(yp-ym);
    if (normal.Length() < 1e-8) return false;
    normal.Normalize();
    if (normal.Dot(previous_normal) < 0) normal = -normal;
    return normal.Dot(previous_normal) > 0.8;
  }
  Q rotation(const V& x, const V& z) {
    const V y = z.Cross(x).Normalized();
    return Q(ignition::math::Matrix3d(x.X(), y.X(), z.X(), x.Y(), y.Y(), z.Y(), x.Z(), y.Z(), z.Z()));
  }
  void step(const common::UpdateInfo& info) {
    queue_.callAvailable(ros::WallDuration(0));
    double dt = (info.simTime-last_time_).Double();
    if (dt < 0) { last_time_ = info.simTime; initialized_ = false; velocity_ = V::Zero; return; }
    if (dt < 0.0099) return;
    last_time_ = info.simTime;
    if (dt > 0.1) { linear_ = angular_ = 0; dt = 0.01; }
    if ((info.simTime-last_command_).Double() > 0.5) command_ = geometry_msgs::Twist();
    auto slew = [](double x, double y, double delta) { return x + std::max(-delta, std::min(delta, y-x)); };
    linear_ = slew(linear_, command_.linear.x, 0.15*dt);
    angular_ = slew(angular_, command_.angular.z, 0.3*dt);
    V forward = Q(normal_, angular_*dt).RotateVector(heading_);
    const V guess = pose_.Pos() - normal_*clearance_ + forward*linear_*dt;
    V contact, n;
    bool ok = true;
    if (initialized_ && std::abs(linear_) < 1e-9 && std::abs(angular_) < 1e-9) {
      contact = pose_.Pos() - normal_*clearance_; n = normal_;
    } else {
      ok = sample(guess, normal_, forward, contact, n);
    }
    P previous = pose_;
    if (ok) {
      forward = (forward - n*forward.Dot(n)).Normalized();
      pose_ = P(contact + n*clearance_, rotation(forward,n));
      heading_ = forward; normal_ = n;
      model_->SetWorldPose(pose_);
      turn_ += angular_*dt;
    } else { linear_ = angular_ = 0; }
    ros::Time stamp(info.simTime.sec, info.simTime.nsec);
    nav_msgs::Odometry odom;
    odom.header.stamp = stamp; odom.header.frame_id = "world"; odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = pose_.Pos().X(); odom.pose.pose.position.y = pose_.Pos().Y(); odom.pose.pose.position.z = pose_.Pos().Z();
    odom.pose.pose.orientation.x = pose_.Rot().X(); odom.pose.pose.orientation.y = pose_.Rot().Y();
    odom.pose.pose.orientation.z = pose_.Rot().Z(); odom.pose.pose.orientation.w = pose_.Rot().W();
    odom.twist.twist.linear.x = linear_; odom.twist.twist.angular.z = angular_;
    odom_pub_.publish(odom);
    broadcaster_.sendTransform(tf::StampedTransform(tf::Transform(
        tf::Quaternion(pose_.Rot().X(),pose_.Rot().Y(),pose_.Rot().Z(),pose_.Rot().W()),
        tf::Vector3(pose_.Pos().X(),pose_.Pos().Y(),pose_.Pos().Z())), stamp, "world", "base_link"));
    // Specific force R^T(a-g), gyro from SO(3) increments. No orientation observation is injected into LIO.
    V velocity = (pose_.Pos()-previous.Pos())/dt;
    V acceleration = (velocity-velocity_)/dt;
    Q increment = previous.Rot().Inverse()*pose_.Rot();
    increment.Normalize();
    V imaginary(increment.X(), increment.Y(), increment.Z());
    if (increment.W() < 0) imaginary = -imaginary;
    const double norm = imaginary.Length();
    V gyro = norm < 1e-12 ? V::Zero : imaginary *
        (2*std::atan2(norm, std::abs(increment.W()))/(norm*dt));
    if (!initialized_) { velocity = V::Zero; acceleration = V::Zero; gyro = V::Zero; }
    velocity_ = velocity;
    V force = pose_.Rot().RotateVectorReverse(acceleration-world_->Gravity());
    sensor_msgs::Imu imu;
    imu.header.stamp = stamp; imu.header.frame_id = "base_link";
    imu.orientation_covariance[0] = -1;
    imu.angular_velocity.x = gyro.X(); imu.angular_velocity.y = gyro.Y(); imu.angular_velocity.z = gyro.Z();
    imu.linear_acceleration.x = force.X(); imu.linear_acceleration.y = force.Y(); imu.linear_acceleration.z = force.Z();
    for (int i : {0,4,8}) { imu.angular_velocity_covariance[i] = 1e-4; imu.linear_acceleration_covariance[i] = 1e-3; }
    if (ok) imu_pub_.publish(imu);
    std_msgs::Bool valid; valid.data = ok; contact_pub_.publish(valid);
    geometry_msgs::Vector3Stamped vector; vector.header = odom.header;
    vector.vector.x = normal_.X(); vector.vector.y = normal_.Y(); vector.vector.z = normal_.Z(); normal_pub_.publish(vector);
    vector.vector.x = heading_.X(); vector.vector.y = heading_.Y(); vector.vector.z = heading_.Z(); heading_pub_.publish(vector);
    std_msgs::Float64 turn; turn.data = turn_; turn_pub_.publish(turn);
    if (!initialized_ && ok) {
      geometry_msgs::PoseStamped initial; initial.header = odom.header; initial.pose = odom.pose.pose;
      initial_pub_.publish(initial); initialized_ = true;
    }
  }
  physics::ModelPtr model_; physics::WorldPtr world_; physics::RayShapePtr ray_;
  physics::Collision_V self_;
  event::ConnectionPtr update_;
  std::unique_ptr<ros::NodeHandle> node_; ros::CallbackQueue queue_;
  ros::Subscriber command_sub_;
  ros::Publisher odom_pub_, imu_pub_, contact_pub_, normal_pub_, heading_pub_, turn_pub_, initial_pub_;
  tf::TransformBroadcaster broadcaster_;
  common::Time last_time_, last_command_;
  geometry_msgs::Twist command_;
  std::string entity_;
  P pose_; V normal_, heading_, velocity_{V::Zero};
  double clearance_{0.052}, radius_{0.06}, linear_{0}, angular_{0}, turn_{0};
  bool initialized_{false};
};
GZ_REGISTER_MODEL_PLUGIN(SurfaceFollowingPlugin)
}
