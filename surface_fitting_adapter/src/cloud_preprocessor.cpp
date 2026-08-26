#include "surface_fitting_adapter.hpp"

#include <boost/filesystem.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace surface_fitting_adapter {
namespace {

Cloud::Ptr finiteCopy(const Cloud& source) {
  Cloud::Ptr output(new Cloud());
  output->reserve(source.size());
  for (const auto& point : source) {
    if (pcl::isFinite(point)) output->push_back(point);
  }
  return output;
}

void writeCleanupReport(const boost::filesystem::path& output_dir,
                        const PreprocessParameters& parameters,
                        const CloudCleanupReport& report) {
  boost::filesystem::create_directories(output_dir);
  std::ofstream output((output_dir / "cloud_cleanup_report.md").string());
  if (!output) {
    throw std::runtime_error("无法创建点云剔除报告");
  }
  output << "# 点云冗余剔除报告\n\n"
         << "本报告由 `surface_fitting_adapter` 的纯 C++ 前处理生成；仿真和 ROS\n"
            "不参与几何剔除。\n\n"
         << "| 项目 | 点数 |\n| --- | ---: |\n"
         << "| 输入 | " << report.input_points << " |\n"
         << "| 有限值 | " << report.finite_points << " |\n"
         << "| ROI 后 | " << report.cropped_points << " |\n"
         << "| 体素后 | " << report.voxel_points << " |\n"
         << "| 主平面内点 | " << report.plane_inliers << " |\n"
         << "| 离群点处理后 | " << report.denoised_points << " |\n"
         << "| 输出 | " << report.output_points << " |\n\n"
         << "- 主平面自动剔除：`" << (report.plane_removed ? "启用" : "未触发")
         << "`。\n"
         << "- 主平面距离阈值：`" << parameters.plane_distance_threshold << " m`。\n"
         << "- 主平面最小内点比例：`" << parameters.plane_min_inlier_ratio << "`。\n"
         << "- 重力方向法向阈值：`" << parameters.plane_normal_cosine << "`。\n"
         << "- 统计滤波邻居数：`" << parameters.sor_mean_k << "`；半径滤波半径：`"
         << parameters.radius_search << " m`。\n\n"
         << "输出文件 `prepared.pcd` 仅用于后续拟合，不覆盖输入文件。\n";
}

}  // namespace

Cloud::Ptr cleanPointCloud(const Cloud& source,
                           const boost::filesystem::path& output_dir,
                           const PreprocessParameters& parameters,
                           CloudCleanupReport* report) {
  if (!report) throw std::invalid_argument("点云剔除报告指针不能为空");
  *report = CloudCleanupReport();
  report->input_points = source.size();

  Cloud::Ptr current = finiteCopy(source);
  report->finite_points = current->size();
  if (parameters.crop_enabled) {
    pcl::CropBox<pcl::PointXYZ> crop;
    crop.setInputCloud(current);
    crop.setMin(Eigen::Vector4f(parameters.crop_min.x(), parameters.crop_min.y(),
                                parameters.crop_min.z(), 1.0F));
    crop.setMax(Eigen::Vector4f(parameters.crop_max.x(), parameters.crop_max.y(),
                                parameters.crop_max.z(), 1.0F));
    Cloud::Ptr cropped(new Cloud());
    crop.filter(*cropped);
    current = cropped;
  }
  report->cropped_points = current->size();

  if (parameters.voxel_leaf > 0.0 && !current->empty()) {
    Cloud::Ptr downsampled(new Cloud());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(current);
    const float leaf = static_cast<float>(parameters.voxel_leaf);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*downsampled);
    current = downsampled;
  }
  report->voxel_points = current->size();

  // 地面通常是采集结果中最大的、且与重力方向一致的平面；只在内点比例足够时删除，
  // 避免把叶片的局部平面误判为地面。
  if (parameters.remove_dominant_plane && current->size() >= 32 &&
      parameters.gravity_axis.norm() > 1.0e-9 &&
      parameters.plane_distance_threshold > 0.0) {
    pcl::SACSegmentation<pcl::PointXYZ> segmentation;
    segmentation.setOptimizeCoefficients(true);
    segmentation.setModelType(pcl::SACMODEL_PLANE);
    segmentation.setMethodType(pcl::SAC_RANSAC);
    segmentation.setDistanceThreshold(parameters.plane_distance_threshold);
    segmentation.setMaxIterations(parameters.plane_max_iterations);
    segmentation.setInputCloud(current);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());
    segmentation.segment(*inliers, *coefficients);
    if (coefficients->values.size() >= 4 && !inliers->indices.empty()) {
      Eigen::Vector3d normal(coefficients->values[0], coefficients->values[1],
                             coefficients->values[2]);
      normal.normalize();
      const Eigen::Vector3d gravity = parameters.gravity_axis.normalized();
      const double alignment = std::abs(normal.dot(gravity));
      const double ratio = static_cast<double>(inliers->indices.size()) /
                           static_cast<double>(current->size());
      if (alignment >= parameters.plane_normal_cosine &&
          ratio >= parameters.plane_min_inlier_ratio) {
        Cloud::Ptr without_plane(new Cloud());
        pcl::ExtractIndices<pcl::PointXYZ> extractor;
        extractor.setInputCloud(current);
        extractor.setIndices(inliers);
        extractor.setNegative(true);
        extractor.filter(*without_plane);
        report->plane_inliers = inliers->indices.size();
        report->plane_removed = true;
        current = without_plane;
      }
    }
  }

  if (parameters.sor_mean_k >= 2 && current->size() > 2) {
    Cloud::Ptr filtered(new Cloud());
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(current);
    sor.setMeanK(std::min<int>(parameters.sor_mean_k,
                               static_cast<int>(current->size() - 1)));
    sor.setStddevMulThresh(parameters.sor_stddev);
    sor.filter(*filtered);
    current = filtered;
  }
  if (parameters.radius_search > 0.0 && current->size() > 3) {
    Cloud::Ptr filtered(new Cloud());
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> radius;
    radius.setInputCloud(current);
    radius.setRadiusSearch(parameters.radius_search);
    radius.setMinNeighborsInRadius(parameters.radius_min_neighbors);
    radius.filter(*filtered);
    current = filtered;
  }
  report->denoised_points = current->size();
  report->output_points = current->size();
  if (current->size() < 16) throw std::runtime_error("点云自动剔除后有效点过少");

  boost::filesystem::create_directories(output_dir);
  if (pcl::io::savePCDFileBinary((output_dir / "prepared.pcd").string(), *current) != 0) {
    throw std::runtime_error("无法写入自动剔除后的 prepared.pcd");
  }
  writeCleanupReport(output_dir, parameters, *report);
  return current;
}

}  // namespace surface_fitting_adapter
