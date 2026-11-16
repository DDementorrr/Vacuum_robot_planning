#include <boost/filesystem.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Trigger.h>
#include <std_msgs/Bool.h>

#include <mutex>
#include <string>

class RegisteredCloudCollector {
 public:
  RegisteredCloudCollector() : private_nh_("~"), cloud_(new Cloud()) {
    private_nh_.param<std::string>("input_topic", input_topic_, "/cloud_registered");
    private_nh_.param<std::string>("output_path", output_path_, "registered_cloud.pcd");
    private_nh_.param("autosave_on_shutdown", autosave_on_shutdown_, true);
    private_nh_.param<std::string>("quality_topic", quality_topic_, "");
    if (!quality_topic_.empty()) {
      quality_subscriber_ = nh_.subscribe<std_msgs::Bool>(quality_topic_, 1,
          [this](const std_msgs::Bool::ConstPtr& message) {
            quality_valid_ = message->data;
            quality_stamp_ = ros::Time::now();
          });
    }
    subscriber_ = nh_.subscribe(input_topic_, 10, &RegisteredCloudCollector::callback, this);
    preview_publisher_ = private_nh_.advertise<sensor_msgs::PointCloud2>("cloud", 1, true);
    save_service_ = private_nh_.advertiseService(
        "save", &RegisteredCloudCollector::saveService, this);
    reset_service_ = private_nh_.advertiseService(
        "reset", &RegisteredCloudCollector::resetService, this);
    status_service_ = private_nh_.advertiseService(
        "status", &RegisteredCloudCollector::statusService, this);
    ROS_INFO_STREAM("Registered cloud collector: " << input_topic_ << " -> "
                                                    << output_path_);
  }

  ~RegisteredCloudCollector() {
    if (autosave_on_shutdown_ && pointCount() > 0) {
      std::string message;
      if (!save(message)) {
        ROS_ERROR_STREAM("PCD autosave failed: " << message);
      }
    }
  }

 private:
  using Point = pcl::PointXYZI;
  using Cloud = pcl::PointCloud<Point>;

  void callback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!quality_topic_.empty() && (!quality_valid_ || (ros::Time::now()-quality_stamp_).toSec() > 0.5)) {
      ROS_WARN_THROTTLE(5.0, "LIO quality unavailable; registered map accumulation paused");
      return;
    }
    Cloud incoming;
    pcl::fromROSMsg(*message, incoming);
    Cloud finite;
    finite.reserve(incoming.size());
    for (const auto& point : incoming) {
      if (pcl::isFinite(point)) {
        finite.push_back(point);
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (frame_id_.empty()) {
        frame_id_ = message->header.frame_id;
      } else if (frame_id_ != message->header.frame_id) {
        ROS_ERROR_THROTTLE(2.0, "Registered cloud frame changed from %s to %s",
                           frame_id_.c_str(), message->header.frame_id.c_str());
        return;
      }
      *cloud_ += finite;
      ++scan_count_;
    }
    publishPreview(message->header);
  }

  Cloud::Ptr snapshot() const {
    Cloud::Ptr source(new Cloud());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      *source = *cloud_;
    }
    return source;
  }

  void publishPreview(const std_msgs::Header& header) {
    if (preview_publisher_.getNumSubscribers() == 0 || scan_count_ % 10 != 0) {
      return;
    }
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(*snapshot(), output);
    output.header = header;
    preview_publisher_.publish(output);
  }

  bool save(std::string& message) const {
    const Cloud::Ptr output = snapshot();
    if (output->empty()) {
      message = "尚未收到有效点云";
      return false;
    }
    const boost::filesystem::path path(output_path_);
    boost::system::error_code error;
    if (!path.parent_path().empty()) {
      boost::filesystem::create_directories(path.parent_path(), error);
    }
    if (error) {
      message = "无法创建输出目录: " + error.message();
      return false;
    }
    if (pcl::io::savePCDFileBinary(output_path_, *output) != 0) {
      message = "PCL 写入失败: " + output_path_;
      return false;
    }
    message = "已保存 " + std::to_string(output->size()) + " 点至 " + output_path_;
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
    frame_id_.clear();
    response.success = true;
    response.message = "点云缓存已清空";
    return true;
  }

  bool statusService(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    std::lock_guard<std::mutex> lock(mutex_);
    response.success = true;
    response.message = "scans=" + std::to_string(scan_count_) +
                       " raw_points=" + std::to_string(cloud_->size()) +
                       " frame=" + frame_id_ + " output=" + output_path_;
    return true;
  }

  std::size_t pointCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return cloud_->size();
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber subscriber_;
  ros::Subscriber quality_subscriber_;
  std::string quality_topic_;
  bool quality_valid_{false};
  ros::Time quality_stamp_;
  ros::Publisher preview_publisher_;
  ros::ServiceServer save_service_;
  ros::ServiceServer reset_service_;
  ros::ServiceServer status_service_;
  mutable std::mutex mutex_;
  Cloud::Ptr cloud_;
  std::string input_topic_;
  std::string output_path_;
  std::string frame_id_;
  bool autosave_on_shutdown_{true};
  std::size_t scan_count_{0};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "registered_cloud_collector");
  RegisteredCloudCollector collector;
  ros::spin();
  return 0;
}
