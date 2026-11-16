#include <cmath>
#include <pcl/io/pcd_io.h>
#include <pcl/common/centroid.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/filter.h>
#include <pcl/registration/icp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64MultiArray.h>
#include <tf/transform_listener.h>
#include <ros/ros.h>

// PCL owns registration; this node only supplies the map, frame contract and gates.
class MapRegistration {
  using Point = pcl::PointXYZ;
  using Cloud = pcl::PointCloud<Point>;
 public:
  MapRegistration() : private_("~"), map_(new Cloud) {
    std::string path;
    private_.param<std::string>("reference_pcd", path, "");
    private_.param("voxel", voxel_, 0.12);
    if (path.empty() || !std::isfinite(voxel_) || voxel_ <= 0 || pcl::io::loadPCDFile(path,*map_) < 0)
      throw std::runtime_error("reference_pcd required; voxel must be positive");
    map_ = filter(map_);
    if (map_->size()<100) throw std::runtime_error("reference map too small");
    tree_.setInputCloud(map_);
    icp_.setInputTarget(map_);
    icp_.setMaximumIterations(40);
    icp_.setMaxCorrespondenceDistance(0.5);
    icp_.setTransformationEpsilon(1e-8);
    icp_.setEuclideanFitnessEpsilon(1e-6);
    alignment_ = node_.advertise<geometry_msgs::TransformStamped>("/localization/map_alignment",1);
    status_ = node_.advertise<std_msgs::Bool>("/localization/map_valid",1);
    metrics_ = node_.advertise<std_msgs::Float64MultiArray>("/localization/registration_metrics",1);
    subscriber_ = node_.subscribe("/lio/cloud_registered",1,&MapRegistration::cloud,this);
    ROS_INFO("Loaded fixed reference map: %zu points",map_->size());
  }
 private:
  Cloud::Ptr filter(Cloud::Ptr input) {
    std::vector<int> indices;
    input->is_dense = false;
    pcl::removeNaNFromPointCloud(*input,*input,indices);
    Cloud::Ptr output(new Cloud);
    pcl::VoxelGrid<Point> voxel;
    voxel.setLeafSize(voxel_,voxel_,voxel_); voxel.setInputCloud(input); voxel.filter(*output);
    return output;
  }
  void cloud(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (msg->header.frame_id != "camera_init" || (msg->header.stamp-last_).toSec()<0.5) return;
    last_ = msg->header.stamp;
    std_msgs::Bool valid; valid.data = false;
    try {
      tf::StampedTransform t;
      listener_.lookupTransform("world","camera_init",ros::Time(0),t);
      if ((msg->header.stamp-t.stamp_).toSec()>0.5) throw std::runtime_error("stale map alignment");
      Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
      for(int i=0;i<3;++i) { guess(i,3)=t.getOrigin()[i]; for(int j=0;j<3;++j) guess(i,j)=t.getBasis()[i][j]; }
      Cloud::Ptr source(new Cloud); pcl::fromROSMsg(*msg,*source); source=filter(source);
      if(source->size()<100) throw std::runtime_error("too few scan points");
      icp_.setInputSource(source);
      Cloud registered; icp_.align(registered,guess);
      Eigen::Matrix4f result=icp_.getFinalTransformation();
      double sum=0; std::size_t inliers=0;
      std::vector<int> index(1); std::vector<float> distance(1);
      for(const auto& p:registered) if(tree_.nearestKSearch(p,1,index,distance)>0 && distance[0]<0.04) { ++inliers; sum+=distance[0]; }
      double ratio=double(inliers)/source->size();
      double mse=inliers ? sum/inliers : 1e6;
      Eigen::Matrix4f correction=result*guess.inverse();
      const double angle=Eigen::AngleAxisf(correction.block<3,3>(0,0)).angle();
      // Gate displacement at the observed cloud, not at an arbitrary world origin.
      Eigen::Vector4f center; pcl::compute3DCentroid(*source,center);
      const double displacement=((result-guess)*center).head<3>().norm();
      valid.data=icp_.hasConverged() && result.allFinite() && ratio>0.7 && mse<0.01 && displacement<0.5 && angle<0.15;
      std_msgs::Float64MultiArray metrics; metrics.data={ratio,std::sqrt(mse),double(source->size()),valid.data ? 1.0 : 0.0}; metrics_.publish(metrics);
      if(valid.data) {
        geometry_msgs::TransformStamped output; output.header=msg->header; output.header.frame_id="world"; output.child_frame_id="camera_init";
        output.transform.translation.x=result(0,3); output.transform.translation.y=result(1,3); output.transform.translation.z=result(2,3);
        Eigen::Quaternionf q(result.block<3,3>(0,0)); q.normalize();
        output.transform.rotation.x=q.x(); output.transform.rotation.y=q.y(); output.transform.rotation.z=q.z(); output.transform.rotation.w=q.w();
        alignment_.publish(output);
      }
    } catch(const std::exception& error) { ROS_WARN_THROTTLE(5.0,"Map registration unavailable: %s",error.what()); }
    status_.publish(valid);
  }
  ros::NodeHandle node_,private_; tf::TransformListener listener_;
  ros::Subscriber subscriber_; ros::Publisher alignment_,status_,metrics_;
  ros::Time last_; Cloud::Ptr map_; double voxel_;
  pcl::IterativeClosestPoint<Point,Point> icp_; pcl::KdTreeFLANN<Point> tree_;
};
int main(int argc,char**argv) {
  ros::init(argc,argv,"lio_map_registration");
  try { MapRegistration node; ros::spin(); } catch(const std::exception& e) { ROS_FATAL("%s",e.what()); return 1; }
}
