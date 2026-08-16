#include <atomic>
#include <algorithm>
#include <functional>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <std_srvs/SetBool.h>

namespace gazebo {

class AdhesionForcePlugin : public ModelPlugin {
 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = std::move(model);
    world_ = model_->GetWorld();

    const std::string link_name =
        sdf->HasElement("link_name") ? sdf->Get<std::string>("link_name") : "base_link";
    link_ = model_->GetLink(link_name);
    if (!link_) {
      gzerr << "[adhesion_force] Link not found: " << link_name << "\n";
      return;
    }

    force_n_ = sdf->HasElement("force_n") ? sdf->Get<double>("force_n") : 600.0;
    ramp_up_time_ =
        sdf->HasElement("ramp_up_time") ? sdf->Get<double>("ramp_up_time") : 0.0;
    bool initially_enabled =
        !sdf->HasElement("enabled") || sdf->Get<bool>("enabled");
    const double publish_rate =
        sdf->HasElement("publish_rate") ? sdf->Get<double>("publish_rate") : 10.0;
    publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

    if (ros::isInitialized()) {
      ros_node_.reset(new ros::NodeHandle("simulation/adhesion"));
      ros_node_->param("initially_enabled", initially_enabled, initially_enabled);
      wrench_pub_ = ros_node_->advertise<geometry_msgs::WrenchStamped>("wrench", 1, true);
      enable_service_ = ros_node_->advertiseService(
          "set_enabled", &AdhesionForcePlugin::setEnabled, this);
    } else {
      gzwarn << "[adhesion_force] ROS is not initialized; force is active without ROS status.\n";
    }
    enabled_.store(initially_enabled);
    enabled_since_sec_.store(world_->SimTime().Double());

    last_publish_time_ = world_->SimTime();
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&AdhesionForcePlugin::onUpdate, this, std::placeholders::_1));

    gzmsg << "[adhesion_force] Applying " << force_n_
          << " N along " << link_->GetScopedName() << " local -Z\n";
  }

 private:
  bool setEnabled(std_srvs::SetBool::Request& request,
                  std_srvs::SetBool::Response& response) {
    enabled_.store(request.data);
    if (request.data) {
      enabled_since_sec_.store(world_->SimTime().Double());
    }
    response.success = true;
    response.message = request.data ? "Adhesion force enabled" : "Adhesion force disabled";
    return true;
  }

  void onUpdate(const common::UpdateInfo& info) {
    double applied_force = 0.0;
    if (enabled_.load()) {
      const double elapsed = std::max(0.0, info.simTime.Double() - enabled_since_sec_.load());
      const double scale = ramp_up_time_ > 0.0
                               ? std::min(1.0, elapsed / ramp_up_time_)
                               : 1.0;
      applied_force = force_n_ * scale;
    }
    if (applied_force > 0.0) {
      link_->AddRelativeForce(ignition::math::Vector3d(0.0, 0.0, -applied_force));
    }

    if (wrench_pub_ &&
        (publish_period_ <= 0.0 ||
         (info.simTime - last_publish_time_).Double() >= publish_period_)) {
      geometry_msgs::WrenchStamped message;
      message.header.stamp = ros::Time::now();
      message.header.frame_id = link_->GetName();
      message.wrench.force.z = -applied_force;
      wrench_pub_.publish(message);
      last_publish_time_ = info.simTime;
    }
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr link_;
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ros::NodeHandle> ros_node_;
  ros::Publisher wrench_pub_;
  ros::ServiceServer enable_service_;
  std::atomic<bool> enabled_{true};
  std::atomic<double> enabled_since_sec_{0.0};
  double force_n_{600.0};
  double ramp_up_time_{0.0};
  double publish_period_{0.1};
  common::Time last_publish_time_;
};

GZ_REGISTER_MODEL_PLUGIN(AdhesionForcePlugin)

}  // namespace gazebo
