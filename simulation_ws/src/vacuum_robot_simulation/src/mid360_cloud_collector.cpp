#include <boost/filesystem.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Trigger.h>
#include <tf/transform_listener.h>

#include <cmath>
#include <mutex>
#include <string>

class Mid360CloudCollector {
 public:
  Mid360CloudCollector() : private_nh_("~") {
    private_nh_.param<std::string>("input_topic", input_topic_,
                                   "/livox/lidar/pointcloud");
    private_nh_.param<std::string>("target_frame", target_frame_, "odom");
    private_nh_.param<std::string>("output_path", output_path_, "blade_full.pcd");
    private_nh_.param("voxel_leaf_size", voxel_leaf_size_, 0.03);
    private_nh_.param("minimum_range", minimum_range_, 0.4);
    private_nh_.param("use_roi", use_roi_, false);
    private_nh_.param("roi_min_x", roi_min_x_, -1.0e9);
    private_nh_.param("roi_max_x", roi_max_x_, 1.0e9);
    private_nh_.param("roi_min_y", roi_min_y_, -1.0e9);
    private_nh_.param("roi_max_y", roi_max_y_, 1.0e9);
    private_nh_.param("roi_min_z", roi_min_z_, -1.0e9);
    private_nh_.param("roi_max_z", roi_max_z_, 1.0e9);
    private_nh_.param("autosave_on_shutdown", autosave_on_shutdown_, true);
    private_nh_.param("preview_period", preview_period_, 2.0);

    cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    subscriber_ = nh_.subscribe(input_topic_, 2, &Mid360CloudCollector::cloudCallback, this);
    preview_publisher_ = private_nh_.advertise<sensor_msgs::PointCloud2>("cloud", 1, true);
    save_service_ = private_nh_.advertiseService(
        "save", &Mid360CloudCollector::saveService, this);
    reset_service_ = private_nh_.advertiseService(
        "reset", &Mid360CloudCollector::resetService, this);
    status_service_ = private_nh_.advertiseService(
        "status", &Mid360CloudCollector::statusService, this);
    preview_timer_ = nh_.createTimer(
        ros::Duration(preview_period_), &Mid360CloudCollector::previewCallback, this);

    ROS_INFO_STREAM("MID360 collector: " << input_topic_ << " -> " << output_path_
                                          << " in frame " << target_frame_);
  }

  ~Mid360CloudCollector() {
    if (autosave_on_shutdown_ && pointCount() > 0) {
      std::string message;
      if (!save(message)) {
        ROS_ERROR_STREAM("MID360 autosave failed: " << message);
      }
    }
  }

 private:
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!transform_listener_.canTransform(
            target_frame_, message->header.frame_id, ros::Time(0))) {
      ROS_WARN_THROTTLE(2.0, "MID360 collector is waiting for %s -> %s TF",
                        message->header.frame_id.c_str(), target_frame_.c_str());
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> sensor_cloud;
    pcl::fromROSMsg(*message, sensor_cloud);

    pcl::PointCloud<pcl::PointXYZI> range_filtered;
    range_filtered.header = sensor_cloud.header;
    range_filtered.reserve(sensor_cloud.size());
    const double minimum_range_squared = minimum_range_ * minimum_range_;
    for (const auto& point : sensor_cloud) {
      const double range_squared = point.x * point.x + point.y * point.y + point.z * point.z;
      if (pcl::isFinite(point) && range_squared >= minimum_range_squared) {
        range_filtered.push_back(point);
      }
    }

    pcl::PointCloud<pcl::PointXYZI> transformed;
    // Gazebo publishes odometry TF one physics tick after the lidar stamp.
    // Use the latest ground-truth pose; at the collection speed this lag is
    // smaller than the configured voxel size.
    range_filtered.header.stamp = 0;
    if (!pcl_ros::transformPointCloud(
            target_frame_, range_filtered, transformed, transform_listener_)) {
      ROS_WARN_THROTTLE(2.0, "MID360 collector is waiting for %s -> %s TF",
                        message->header.frame_id.c_str(), target_frame_.c_str());
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> accepted;
    accepted.reserve(transformed.size());
    for (const auto& point : transformed) {
      if (!use_roi_ ||
          (point.x >= roi_min_x_ && point.x <= roi_max_x_ &&
           point.y >= roi_min_y_ && point.y <= roi_max_y_ &&
           point.z >= roi_min_z_ && point.z <= roi_max_z_)) {
        accepted.push_back(point);
      }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    *cloud_ += accepted;
    ++scan_count_;
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr filteredCopy() const {
    pcl::PointCloud<pcl::PointXYZI>::Ptr source(new pcl::PointCloud<pcl::PointXYZI>());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      *source = *cloud_;
    }
    if (voxel_leaf_size_ <= 0.0 || source->empty()) {
      return source;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::VoxelGrid<pcl::PointXYZI> voxel_grid;
    voxel_grid.setInputCloud(source);
    const float leaf = static_cast<float>(voxel_leaf_size_);
    voxel_grid.setLeafSize(leaf, leaf, leaf);
    voxel_grid.filter(*filtered);
    return filtered;
  }

  void previewCallback(const ros::TimerEvent&) {
    if (preview_publisher_.getNumSubscribers() == 0 || pointCount() == 0) {
      return;
    }
    const auto preview = filteredCopy();
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(*preview, message);
    message.header.stamp = ros::Time::now();
    message.header.frame_id = target_frame_;
    preview_publisher_.publish(message);
  }

  bool save(std::string& message) const {
    const auto output = filteredCopy();
    if (output->empty()) {
      message = "no accumulated points";
      return false;
    }

    const boost::filesystem::path path(output_path_);
    boost::system::error_code error;
    if (!path.parent_path().empty()) {
      boost::filesystem::create_directories(path.parent_path(), error);
      if (error) {
        message = "cannot create output directory: " + error.message();
        return false;
      }
    }
    if (pcl::io::savePCDFileBinary(output_path_, *output) != 0) {
      message = "PCL failed to write " + output_path_;
      return false;
    }
    message = "saved " + std::to_string(output->size()) + " points to " + output_path_;
    ROS_INFO_STREAM(message);
    return true;
  }

  bool saveService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    response.success = save(response.message);
    return true;
  }

  bool resetService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    std::lock_guard<std::mutex> lock(mutex_);
    cloud_->clear();
    scan_count_ = 0;
    response.success = true;
    response.message = "accumulated cloud cleared";
    return true;
  }

  bool statusService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    std::lock_guard<std::mutex> lock(mutex_);
    response.success = true;
    response.message = "scans=" + std::to_string(scan_count_) +
                       " raw_points=" + std::to_string(cloud_->size()) +
                       " output=" + output_path_;
    return true;
  }

  std::size_t pointCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cloud_->size();
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber subscriber_;
  ros::Publisher preview_publisher_;
  ros::ServiceServer save_service_;
  ros::ServiceServer reset_service_;
  ros::ServiceServer status_service_;
  ros::Timer preview_timer_;
  tf::TransformListener transform_listener_;
  mutable std::mutex mutex_;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_;
  std::string input_topic_;
  std::string target_frame_;
  std::string output_path_;
  double voxel_leaf_size_{0.03};
  double minimum_range_{0.4};
  double preview_period_{2.0};
  bool autosave_on_shutdown_{true};
  bool use_roi_{false};
  double roi_min_x_{-1.0e9};
  double roi_max_x_{1.0e9};
  double roi_min_y_{-1.0e9};
  double roi_max_y_{1.0e9};
  double roi_min_z_{-1.0e9};
  double roi_max_z_{1.0e9};
  std::size_t scan_count_{0};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "mid360_cloud_collector");
  Mid360CloudCollector collector;
  ros::spin();
  return 0;
}
