#include <ros/ros.h>

#include <livox_laser_simulation/CustomMsg.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <string>

class Mid360MessageAdapter {
 public:
  Mid360MessageAdapter() : private_nh_("~") {
    private_nh_.param<std::string>("input_topic", input_topic_, "/sim/livox/lidar_raw");
    private_nh_.param<std::string>("output_topic", output_topic_, "/livox/lidar");
    private_nh_.param<std::string>("pointcloud_topic", pointcloud_topic_,
                                   "/livox/lidar/pointcloud");
    private_nh_.param<std::string>("frame_id", frame_id_, "livox_frame");
    private_nh_.param("instantaneous_scan", instantaneous_scan_, false);

    publisher_ = nh_.advertise<livox_ros_driver2::CustomMsg>(output_topic_, 5);
    pointcloud_publisher_ = nh_.advertise<sensor_msgs::PointCloud2>(pointcloud_topic_, 5);
    subscriber_ = nh_.subscribe(input_topic_, 5, &Mid360MessageAdapter::callback, this);
    ROS_INFO_STREAM("MID360 adapter: " << input_topic_ << " -> " << output_topic_
                                        << " + " << pointcloud_topic_);
  }

 private:
  void callback(const livox_laser_simulation::CustomMsg::ConstPtr& input) {
    livox_ros_driver2::CustomMsg output;
    output.header = input->header;
    output.header.frame_id = frame_id_;
    output.timebase = instantaneous_scan_ ? input->header.stamp.toNSec() : input->timebase;
    output.lidar_id = input->lidar_id;
    output.rsvd = input->rsvd;
    output.points.reserve(input->points.size());

    for (const auto& source : input->points) {
      livox_ros_driver2::CustomPoint point;
      point.offset_time = instantaneous_scan_ ? 0 : source.offset_time;
      point.x = source.x;
      point.y = source.y;
      point.z = source.z;
      point.reflectivity = source.reflectivity;
      point.tag = source.tag;
      point.line = source.line;
      output.points.push_back(point);
    }

    output.point_num = static_cast<uint32_t>(output.points.size());
    publisher_.publish(output);

    sensor_msgs::PointCloud2 cloud;
    cloud.header = output.header;
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
        4, "x", 1, sensor_msgs::PointField::FLOAT32,
        "y", 1, sensor_msgs::PointField::FLOAT32,
        "z", 1, sensor_msgs::PointField::FLOAT32,
        "intensity", 1, sensor_msgs::PointField::FLOAT32);
    modifier.resize(output.points.size());

    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> intensity(cloud, "intensity");
    for (const auto& point : output.points) {
      *x = point.x;
      *y = point.y;
      *z = point.z;
      *intensity = static_cast<float>(point.reflectivity);
      ++x;
      ++y;
      ++z;
      ++intensity;
    }
    pointcloud_publisher_.publish(cloud);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Publisher publisher_;
  ros::Publisher pointcloud_publisher_;
  ros::Subscriber subscriber_;
  std::string input_topic_;
  std::string output_topic_;
  std::string pointcloud_topic_;
  std::string frame_id_;
  bool instantaneous_scan_{false};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "mid360_message_adapter");
  Mid360MessageAdapter adapter;
  ros::spin();
  return 0;
}
