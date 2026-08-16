#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <ignition/math/Matrix3.hh>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <tf/transform_broadcaster.h>

namespace gazebo {

class SurfaceFollowingPlugin : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = std::move(model);
    world_ = model_->GetWorld();

    if (!ros::isInitialized()) {
      gzerr << "[surface_following] ROS is not initialized\n";
      return;
    }

    readParameter(sdf, "command_topic", command_topic_,
                  std::string("/simulation/rover_surface/cmd_vel"));
    readParameter(sdf, "odometry_topic", odometry_topic_,
                  std::string("/simulation/rover_surface/odom"));
    readParameter(sdf, "contact_topic", contact_topic_,
                  std::string("/simulation/rover_surface/contact_valid"));
    readParameter(sdf, "normal_topic", normal_topic_,
                  std::string("/simulation/rover_surface/normal"));
    readParameter(sdf, "heading_topic", heading_topic_,
                  std::string("/simulation/rover_surface/heading"));
    readParameter(sdf, "integrated_turn_topic", integrated_turn_topic_,
                  std::string("/simulation/rover_surface/integrated_turn"));
    readParameter(sdf, "odometry_frame", odometry_frame_, std::string("odom"));
    readParameter(sdf, "base_frame", base_frame_, std::string("base_link"));
    readParameter(sdf, "surface_entity", surface_entity_,
                  std::string("wind_turbine_blade"));
    readParameter(sdf, "sample_radius", sample_radius_, 0.28);
    readParameter(sdf, "surface_clearance", surface_clearance_, 0.052);
    readParameter(sdf, "ray_above", ray_above_, 10.0);
    readParameter(sdf, "ray_below", ray_below_, 20.0);
    readParameter(sdf, "self_skip_margin", self_skip_margin_, 0.02);
    readParameter(sdf, "maximum_self_hits", maximum_self_hits_, 32);
    readParameter(sdf, "command_timeout", command_timeout_, 0.5);
    readParameter(sdf, "odometry_rate", odometry_rate_, 50.0);
    readParameter(sdf, "hold_on_surface_loss", hold_on_surface_loss_, true);

    ray_ = boost::dynamic_pointer_cast<physics::RayShape>(
        world_->Physics()->CreateShape("ray", physics::CollisionPtr()));
    if (!ray_) {
      gzerr << "[surface_following] Cannot create physics ray\n";
      return;
    }
    ray_->Init();

    for (const auto& link : model_->GetLinks()) {
      const auto collisions = link->GetCollisions();
      self_collisions_.insert(
          self_collisions_.end(), collisions.begin(), collisions.end());
    }

    ros_node_.reset(new ros::NodeHandle());
    ros_node_->setCallbackQueue(&callback_queue_);
    command_subscriber_ = ros_node_->subscribe(
        command_topic_, 1, &SurfaceFollowingPlugin::commandCallback, this);
    odometry_publisher_ = ros_node_->advertise<nav_msgs::Odometry>(odometry_topic_, 1);
    contact_publisher_ = ros_node_->advertise<std_msgs::Bool>(contact_topic_, 1, true);
    normal_publisher_ =
        ros_node_->advertise<geometry_msgs::Vector3Stamped>(normal_topic_, 1);
    heading_publisher_ =
        ros_node_->advertise<geometry_msgs::Vector3Stamped>(heading_topic_, 1);
    integrated_turn_publisher_ =
        ros_node_->advertise<std_msgs::Float64>(integrated_turn_topic_, 1, true);

    const auto pose = model_->WorldPose();
    position_x_ = pose.Pos().X();
    position_y_ = pose.Pos().Y();
    last_valid_pose_ = pose;
    last_update_time_ = world_->SimTime();
    last_command_time_ = world_->SimTime();
    last_odometry_time_ = world_->SimTime();

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&SurfaceFollowingPlugin::onUpdate, this, std::placeholders::_1));
    gzmsg << "[surface_following] Surface-constrained control on " << command_topic_
          << ", target entity contains '" << surface_entity_ << "'\n";
  }

 private:
  template <typename T>
  void readParameter(const sdf::ElementPtr& sdf, const std::string& name,
                     T& output, const T& default_value) {
    output = sdf->HasElement(name) ? sdf->Get<T>(name) : default_value;
  }

  void commandCallback(const geometry_msgs::Twist::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = *message;
    last_command_time_ = world_->SimTime();
  }

  bool queryHeight(double x, double y, double reference_z, double& height) {
    ignition::math::Vector3d start(x, y, reference_z + ray_above_);
    const ignition::math::Vector3d end(x, y, reference_z - ray_below_);
    const std::string model_name = model_->GetName();
    for (int attempt = 0; attempt <= maximum_self_hits_; ++attempt) {
      ray_->SetPoints(start, end);
      ray_->Update();
      double distance = 0.0;
      std::string entity;
      ray_->GetIntersection(distance, entity);
      if (entity.empty() || !std::isfinite(distance) || distance < 0.0 ||
          distance > (start - end).Length()) {
        return false;
      }
      if (entity.find(surface_entity_) != std::string::npos) {
        height = start.Z() - distance;
        return std::isfinite(height);
      }
      if (entity.find(model_name) == std::string::npos) {
        return false;
      }

      // A tilted rover may enter one of its own vertical sampling rays.
      // Resume just below that hit instead of treating it as surface loss.
      start.Z() -= std::max(distance + self_skip_margin_, self_skip_margin_);
      if (start.Z() <= end.Z()) {
        return false;
      }
    }
    return false;
  }

  bool sampleSurface(double x, double y, double reference_z, double& height,
                     ignition::math::Vector3d& normal) {
    double positive_x = 0.0;
    double negative_x = 0.0;
    double positive_y = 0.0;
    double negative_y = 0.0;
    setSelfVisibleToRays(false);
    const bool valid = queryHeight(
                           x + sample_radius_, y, reference_z, positive_x) &&
                       queryHeight(
                           x - sample_radius_, y, reference_z, negative_x) &&
                       queryHeight(
                           x, y + sample_radius_, reference_z, positive_y) &&
                       queryHeight(
                           x, y - sample_radius_, reference_z, negative_y);
    setSelfVisibleToRays(true);
    if (!valid) {
      return false;
    }

    height = 0.25 * (positive_x + negative_x + positive_y + negative_y);
    const double dz_dx = (positive_x - negative_x) / (2.0 * sample_radius_);
    const double dz_dy = (positive_y - negative_y) / (2.0 * sample_radius_);
    normal.Set(-dz_dx, -dz_dy, 1.0);
    normal.Normalize();
    return normal.Z() > 0.1;
  }

  void setSelfVisibleToRays(bool visible) {
    const unsigned int category = visible ? GZ_ALL_COLLIDE : GZ_GHOST_COLLIDE;
    for (const auto& collision : self_collisions_) {
      collision->SetCategoryBits(category);
    }
  }

  ignition::math::Vector3d projectHeading(
      const ignition::math::Vector3d& heading,
      const ignition::math::Vector3d& normal) const {
    ignition::math::Vector3d projected = heading - normal * heading.Dot(normal);
    if (projected.Length() < 1.0e-6) {
      projected = ignition::math::Vector3d::UnitX -
                  normal * normal.Dot(ignition::math::Vector3d::UnitX);
    }
    projected.Normalize();
    return projected;
  }

  ignition::math::Quaterniond makeRotation(
      const ignition::math::Vector3d& heading,
      const ignition::math::Vector3d& normal) const {
    ignition::math::Vector3d lateral = normal.Cross(heading);
    lateral.Normalize();
    const ignition::math::Matrix3d matrix(
        heading.X(), lateral.X(), normal.X(), heading.Y(), lateral.Y(), normal.Y(),
        heading.Z(), lateral.Z(), normal.Z());
    return ignition::math::Quaterniond(matrix);
  }

  geometry_msgs::Twist currentCommand(const common::Time& sim_time) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if ((sim_time - last_command_time_).Double() > command_timeout_) {
      return geometry_msgs::Twist();
    }
    return command_;
  }

  void publishState(const common::Time& sim_time, bool contact_valid,
                    const ignition::math::Vector3d& normal,
                    const geometry_msgs::Twist& command) {
    std_msgs::Bool contact;
    contact.data = contact_valid;
    contact_publisher_.publish(contact);

    geometry_msgs::Vector3Stamped normal_message;
    normal_message.header.stamp = ros::Time::now();
    normal_message.header.frame_id = odometry_frame_;
    normal_message.vector.x = normal.X();
    normal_message.vector.y = normal.Y();
    normal_message.vector.z = normal.Z();
    normal_publisher_.publish(normal_message);

    geometry_msgs::Vector3Stamped heading_message;
    heading_message.header = normal_message.header;
    heading_message.vector.x = heading_.X();
    heading_message.vector.y = heading_.Y();
    heading_message.vector.z = heading_.Z();
    heading_publisher_.publish(heading_message);

    std_msgs::Float64 integrated_turn_message;
    integrated_turn_message.data = integrated_turn_;
    integrated_turn_publisher_.publish(integrated_turn_message);

    const double period = odometry_rate_ > 0.0 ? 1.0 / odometry_rate_ : 0.0;
    if (period > 0.0 && (sim_time - last_odometry_time_).Double() < period) {
      return;
    }
    last_odometry_time_ = sim_time;
    const auto pose = model_->WorldPose();
    nav_msgs::Odometry odometry;
    odometry.header.stamp = ros::Time::now();
    odometry.header.frame_id = odometry_frame_;
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose.position.x = pose.Pos().X();
    odometry.pose.pose.position.y = pose.Pos().Y();
    odometry.pose.pose.position.z = pose.Pos().Z();
    odometry.pose.pose.orientation.w = pose.Rot().W();
    odometry.pose.pose.orientation.x = pose.Rot().X();
    odometry.pose.pose.orientation.y = pose.Rot().Y();
    odometry.pose.pose.orientation.z = pose.Rot().Z();
    odometry.twist.twist = command;
    odometry_publisher_.publish(odometry);

    tf::Transform transform;
    transform.setOrigin(tf::Vector3(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z()));
    transform.setRotation(tf::Quaternion(pose.Rot().X(), pose.Rot().Y(),
                                         pose.Rot().Z(), pose.Rot().W()));
    transform_broadcaster_.sendTransform(tf::StampedTransform(
        transform, odometry.header.stamp, odometry_frame_, base_frame_));
  }

  void onUpdate(const common::UpdateInfo& info) {
    callback_queue_.callAvailable(ros::WallDuration(0.0));
    const double dt = std::max(
        0.0, std::min(0.02, (info.simTime - last_update_time_).Double()));
    last_update_time_ = info.simTime;
    const geometry_msgs::Twist command = currentCommand(info.simTime);
    const auto current_pose = model_->WorldPose();

    double surface_height = 0.0;
    ignition::math::Vector3d normal = last_normal_;
    bool valid = sampleSurface(position_x_, position_y_, current_pose.Pos().Z(),
                               surface_height, normal);
    if (!valid) {
      model_->SetLinearVel(ignition::math::Vector3d::Zero);
      model_->SetAngularVel(ignition::math::Vector3d::Zero);
      if (hold_on_surface_loss_ && initialized_) {
        model_->SetWorldPose(last_valid_pose_);
      }
      publishState(info.simTime, false, last_normal_, geometry_msgs::Twist());
      return;
    }

    if (!initialized_) {
      heading_ = projectHeading(
          current_pose.Rot().RotateVector(ignition::math::Vector3d::UnitX), normal);
      heading_yaw_ = std::atan2(heading_.Y(), heading_.X());
      initialized_ = true;
    }
    heading_yaw_ += command.angular.z * dt;
    integrated_turn_ += command.angular.z * dt;
    heading_ = projectHeading(
        ignition::math::Vector3d(
            std::cos(heading_yaw_), std::sin(heading_yaw_), 0.0),
        normal);

    const double candidate_x = position_x_ + heading_.X() * command.linear.x * dt;
    const double candidate_y = position_y_ + heading_.Y() * command.linear.x * dt;
    double candidate_height = 0.0;
    ignition::math::Vector3d candidate_normal;
    if (sampleSurface(candidate_x, candidate_y, current_pose.Pos().Z(),
                      candidate_height, candidate_normal)) {
      position_x_ = candidate_x;
      position_y_ = candidate_y;
      surface_height = candidate_height;
      normal = candidate_normal;
      heading_ = projectHeading(
          ignition::math::Vector3d(
              std::cos(heading_yaw_), std::sin(heading_yaw_), 0.0),
          normal);
    } else if (std::abs(command.linear.x) > 1.0e-6) {
      valid = false;
    }

    const ignition::math::Quaterniond rotation = makeRotation(heading_, normal);
    const ignition::math::Pose3d constrained_pose(
        position_x_, position_y_, surface_height + surface_clearance_, rotation.Roll(),
        rotation.Pitch(), rotation.Yaw());
    model_->SetLinearVel(ignition::math::Vector3d::Zero);
    model_->SetAngularVel(ignition::math::Vector3d::Zero);
    model_->SetWorldPose(constrained_pose);
    last_valid_pose_ = constrained_pose;
    last_normal_ = normal;
    publishState(info.simTime, valid, normal, command);
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::RayShapePtr ray_;
  physics::Collision_V self_collisions_;
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ros::NodeHandle> ros_node_;
  ros::CallbackQueue callback_queue_;
  ros::Subscriber command_subscriber_;
  ros::Publisher odometry_publisher_;
  ros::Publisher contact_publisher_;
  ros::Publisher normal_publisher_;
  ros::Publisher heading_publisher_;
  ros::Publisher integrated_turn_publisher_;
  tf::TransformBroadcaster transform_broadcaster_;
  std::mutex command_mutex_;
  geometry_msgs::Twist command_;
  common::Time last_command_time_;
  common::Time last_update_time_;
  common::Time last_odometry_time_;
  ignition::math::Vector3d heading_{ignition::math::Vector3d::UnitX};
  ignition::math::Vector3d last_normal_{ignition::math::Vector3d::UnitZ};
  ignition::math::Pose3d last_valid_pose_;
  std::string command_topic_;
  std::string odometry_topic_;
  std::string contact_topic_;
  std::string normal_topic_;
  std::string heading_topic_;
  std::string integrated_turn_topic_;
  std::string odometry_frame_;
  std::string base_frame_;
  std::string surface_entity_;
  double position_x_{0.0};
  double position_y_{0.0};
  double sample_radius_{0.28};
  double surface_clearance_{0.052};
  double ray_above_{10.0};
  double ray_below_{20.0};
  double self_skip_margin_{0.02};
  double command_timeout_{0.5};
  double odometry_rate_{50.0};
  double integrated_turn_{0.0};
  double heading_yaw_{0.0};
  int maximum_self_hits_{32};
  bool hold_on_surface_loss_{true};
  bool initialized_{false};
};

GZ_REGISTER_MODEL_PLUGIN(SurfaceFollowingPlugin)

}  // namespace gazebo
