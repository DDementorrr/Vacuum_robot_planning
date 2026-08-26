#include <boost/filesystem.hpp>
#include <pcl/common/point_tests.h>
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

class RawCloudCollector {
 public:
  RawCloudCollector() : private_nh_("~") {
    private_nh_.param<std::string>("input_topic", input_topic_,
                                   "/livox/lidar/pointcloud");
    private_nh_.param<std::string>("target_frame", target_frame_, "odom");
    private_nh_.param<std::string>("output_path", output_path_, "blade_full.pcd");
    private_nh_.param("autosave_on_shutdown", autosave_on_shutdown_, true);
    private_nh_.param("preview_period", preview_period_, 2.0);
    private_nh_.param("use_message_time", use_message_time_, true);
    private_nh_.param("allow_latest_tf_fallback", allow_latest_tf_fallback_, false);
    private_nh_.param("tf_wait_timeout", tf_wait_timeout_, 0.02);

    cloud_.reset(new pcl::PointCloud<pcl::PointXYZI>());
    subscriber_ = nh_.subscribe(input_topic_, 2, &RawCloudCollector::cloudCallback, this);
    preview_publisher_ = private_nh_.advertise<sensor_msgs::PointCloud2>("cloud", 1, true);
    save_service_ = private_nh_.advertiseService(
        "save", &RawCloudCollector::saveService, this);
    reset_service_ = private_nh_.advertiseService(
        "reset", &RawCloudCollector::resetService, this);
    status_service_ = private_nh_.advertiseService(
        "status", &RawCloudCollector::statusService, this);
    preview_timer_ = nh_.createTimer(
        ros::Duration(preview_period_), &RawCloudCollector::previewCallback, this);

    ROS_INFO_STREAM("Raw MID360 collector: " << input_topic_ << " -> " << output_path_
                                             << " in frame " << target_frame_
                                             << "; no ROI, voxel or outlier filtering");
  }

  ~RawCloudCollector() {
    if (autosave_on_shutdown_ && pointCount() > 0) {
      std::string message;
      if (!save(message)) {
        ROS_ERROR_STREAM("MID360 autosave failed: " << message);
      }
    }
  }

 private:
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    const ros::Time message_time = message->header.stamp;
    const bool has_message_time = use_message_time_ && !message_time.isZero();
    ros::Time transform_time = has_message_time ? message_time : ros::Time(0);

    // 对每帧只做一次明确的时间选择，避免检查和实际变换使用不同时间。
    bool exact_transform_available = transform_listener_.waitForTransform(
        target_frame_, message->header.frame_id, transform_time,
        ros::Duration(tf_wait_timeout_));
    if (!exact_transform_available && has_message_time && allow_latest_tf_fallback_) {
      if (transform_listener_.waitForTransform(
              target_frame_, message->header.frame_id, ros::Time(0),
              ros::Duration(tf_wait_timeout_))) {
        transform_time = ros::Time(0);
      } else {
        ROS_WARN_THROTTLE(2.0, "MID360 collector is waiting for %s -> %s TF",
                          message->header.frame_id.c_str(), target_frame_.c_str());
        return;
      }
    } else if (!exact_transform_available) {
      ROS_WARN_THROTTLE(2.0, "MID360 collector is waiting for %s -> %s TF",
                        message->header.frame_id.c_str(), target_frame_.c_str());
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> sensor_cloud;
    pcl::fromROSMsg(*message, sensor_cloud);

    pcl::PointCloud<pcl::PointXYZI> transformed;
    // PCL ROS 变换接口读取点云 header.stamp；0 表示使用最新 TF。
    sensor_cloud.header.stamp = pcl_conversions::toPCL(transform_time);
    if (!pcl_ros::transformPointCloud(
            target_frame_, sensor_cloud, transformed, transform_listener_)) {
      ROS_WARN_THROTTLE(2.0, "MID360 collector is waiting for %s -> %s TF",
                        message->header.frame_id.c_str(), target_frame_.c_str());
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    *cloud_ += transformed;
    ++scan_count_;
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr snapshot() const {
    pcl::PointCloud<pcl::PointXYZI>::Ptr source(new pcl::PointCloud<pcl::PointXYZI>());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      *source = *cloud_;
    }
    return source;
  }

  void previewCallback(const ros::TimerEvent&) {
    if (preview_publisher_.getNumSubscribers() == 0 || pointCount() == 0) {
      return;
    }
    const auto preview = snapshot();
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(*preview, message);
    message.header.stamp = ros::Time::now();
    message.header.frame_id = target_frame_;
    preview_publisher_.publish(message);
  }

  bool save(std::string& message) const {
    const auto output = snapshot();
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
  double preview_period_{2.0};
  double tf_wait_timeout_{0.02};
  bool autosave_on_shutdown_{true};
  bool use_message_time_{true};
  bool allow_latest_tf_fallback_{false};
  std::size_t scan_count_{0};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "raw_cloud_collector");
  RawCloudCollector collector;
  ros::spin();
  return 0;
}
