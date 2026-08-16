#include "surface_fitting_adapter.hpp"

#include "nurbs.h"

#include <boost/filesystem.hpp>
#include <Eigen/Eigenvalues>
#include <pcl/PolygonMesh.h>
#include <pcl/common/centroid.h>
#include <pcl/common/common.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/vtk_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/search/kdtree.h>
#include <pcl/surface/gp3.h>
#include <pcl/surface/mls.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <stdexcept>

namespace surface_fitting_adapter {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct Triangle {
  Eigen::Vector3d a;
  Eigen::Vector3d b;
  Eigen::Vector3d c;
  Eigen::Vector3d normal;
  double area{0.0};
};

std::vector<Triangle> loadBinaryStl(const std::string& input, double scale) {
  std::ifstream stream(input, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("无法打开 STL: " + input);
  }
  char header[80];
  stream.read(header, sizeof(header));
  std::uint32_t count = 0;
  stream.read(reinterpret_cast<char*>(&count), sizeof(count));
  if (!stream || count == 0 || count > 100000000) {
    throw std::runtime_error("STL 三角面数量无效: " + input);
  }
  std::vector<Triangle> triangles;
  triangles.reserve(count);
  for (std::uint32_t index = 0; index < count; ++index) {
    float values[12];
    std::uint16_t attribute = 0;
    stream.read(reinterpret_cast<char*>(values), sizeof(values));
    stream.read(reinterpret_cast<char*>(&attribute), sizeof(attribute));
    if (!stream) {
      throw std::runtime_error("STL 三角面数据不完整: " + input);
    }
    Triangle triangle;
    triangle.a = scale * Eigen::Vector3d(values[3], values[4], values[5]);
    triangle.b = scale * Eigen::Vector3d(values[6], values[7], values[8]);
    triangle.c = scale * Eigen::Vector3d(values[9], values[10], values[11]);
    const Eigen::Vector3d cross = (triangle.b - triangle.a).cross(triangle.c - triangle.a);
    triangle.area = 0.5 * cross.norm();
    if (triangle.area > 1.0e-12) {
      triangle.normal = cross.normalized();
      triangles.push_back(triangle);
    }
  }
  return triangles;
}

PcaFrame calculatePca(const Cloud& cloud) {
  if (cloud.empty()) {
    throw std::runtime_error("PCA 输入点云为空");
  }
  Eigen::Vector4f centroid;
  pcl::compute3DCentroid(cloud, centroid);
  Eigen::Matrix3f covariance;
  pcl::computeCovarianceMatrixNormalized(cloud, centroid, covariance);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("PCA 特征分解失败");
  }
  PcaFrame result;
  result.centroid = centroid.head<3>().cast<double>();
  result.eigenvalues = solver.eigenvalues().cast<double>();
  result.eigenvectors = solver.eigenvectors().cast<double>();
  // 对叶片轴向采用最长方向，并固定到世界 +X 半空间；mesh 也沿 X 轴建模。
  if (result.axis().dot(Eigen::Vector3d::UnitX()) < 0.0) {
    result.eigenvectors.col(2) *= -1.0;
  }
  return result;
}

void writeCloud(const boost::filesystem::path& path, const Cloud& cloud) {
  if (pcl::io::savePCDFileBinary(path.string(), cloud) != 0) {
    throw std::runtime_error("无法写入 PCD: " + path.string());
  }
}

Cloud::Ptr finiteCopy(const Cloud& input) {
  Cloud::Ptr result(new Cloud());
  result->reserve(input.size());
  for (const auto& point : input) {
    if (pcl::isFinite(point)) {
      result->push_back(point);
    }
  }
  return result;
}

Cloud::Ptr sampleTriangles(const std::vector<Triangle>& triangles,
                           const Eigen::Vector3d& axis,
                           double threshold,
                           std::size_t sample_count,
                           std::size_t* side_triangles) {
  std::vector<const Triangle*> side;
  side.reserve(triangles.size());
  double total_area = 0.0;
  for (const auto& triangle : triangles) {
    if (std::abs(triangle.normal.dot(axis)) < threshold) {
      side.push_back(&triangle);
      total_area += triangle.area;
    }
  }
  if (side.empty() || total_area <= 0.0) {
    throw std::runtime_error("STL 侧面筛选为空，请降低端面法向阈值");
  }
  if (side_triangles) {
    *side_triangles = side.size();
  }
  std::vector<double> cumulative;
  cumulative.reserve(side.size());
  double sum = 0.0;
  for (const auto* triangle : side) {
    sum += triangle->area;
    cumulative.push_back(sum);
  }
  const std::size_t count = std::max<std::size_t>(sample_count, side.size());
  Cloud::Ptr result(new Cloud());
  result->reserve(count);
  std::mt19937 generator(20260813U);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::uniform_real_distribution<double> area_distribution(0.0, total_area);
  for (std::size_t index = 0; index < count; ++index) {
    const double target = area_distribution(generator);
    const auto iterator = std::lower_bound(cumulative.begin(), cumulative.end(), target);
    const std::size_t triangle_index =
        std::min<std::size_t>(side.size() - 1, iterator - cumulative.begin());
    const auto& triangle = *side[triangle_index];
    double u = unit(generator);
    double v = unit(generator);
    if (u + v > 1.0) {
      u = 1.0 - u;
      v = 1.0 - v;
    }
    const Eigen::Vector3d point = triangle.a + u * (triangle.b - triangle.a) +
                                  v * (triangle.c - triangle.a);
    pcl::PointXYZ output;
    output.x = point.x();
    output.y = point.y();
    output.z = point.z();
    result->push_back(output);
  }
  return result;
}

double angularDistance(double first, double second) {
  double difference = std::fmod(first - second + kPi, 2.0 * kPi);
  if (difference < 0.0) {
    difference += 2.0 * kPi;
  }
  return std::abs(difference - kPi);
}

Eigen::Vector3d radialBasis(const PcaFrame& pca, int column) {
  Eigen::Vector3d basis = pca.eigenvectors.col(column);
  basis -= basis.dot(pca.axis()) * pca.axis();
  return basis.normalized();
}

void writeUvOutputs(surface_reconstructor::Nurbs& surface,
                    const FitParameters& parameters,
                    const boost::filesystem::path& directory) {
  std::ofstream grid((directory / "uv_grid.csv").string());
  std::ofstream path((directory / "uv_scan_path.csv").string());
  grid << std::fixed << std::setprecision(8) << "u,v,x,y,z,nx,ny,nz\n";
  path << std::fixed << std::setprecision(8) << "index,u,v,x,y,z,nx,ny,nz\n";
  std::size_t index = 0;
  for (int row = 0; row < parameters.uv_resolution; ++row) {
    const double v = static_cast<double>(row) / (parameters.uv_resolution - 1);
    for (int offset = 0; offset < parameters.uv_resolution; ++offset) {
      const int column = row % 2 == 0 ? offset : parameters.uv_resolution - 1 - offset;
      const double u = static_cast<double>(column) / (parameters.uv_resolution - 1);
      Eigen::Vector3d position;
      Eigen::Vector3d normal;
      if (surface.getPos(u, v, position) != 0 || surface.getNormal(u, v, normal) != 0) {
        throw std::runtime_error("NURBS UV 采样失败");
      }
      normal.normalize();
      grid << u << ',' << v << ',' << position.x() << ',' << position.y() << ','
           << position.z() << ',' << normal.x() << ',' << normal.y() << ',' << normal.z()
           << '\n';
      path << index++ << ',' << u << ',' << v << ',' << position.x() << ',' << position.y()
           << ',' << position.z() << ',' << normal.x() << ',' << normal.y() << ','
           << normal.z() << '\n';
    }
  }
}

std::vector<Eigen::Vector3d> extractMeshTriangles(
    surface_reconstructor::Nurbs& surface, int resolution) {
  if (surface.convertToMesh(resolution) != 0) {
    throw std::runtime_error("无法提取 NURBS 三角面");
  }
  const Eigen::MatrixXd& mesh = surface.getMeshTriangles();
  std::vector<Eigen::Vector3d> triangles;
  triangles.reserve(static_cast<std::size_t>(mesh.rows()) * 3);
  for (Eigen::Index row = 0; row < mesh.rows(); ++row) {
    for (int vertex = 0; vertex < 3; ++vertex) {
      const Eigen::Index offset = vertex * 3;
      const Eigen::Vector3d point(mesh(row, offset), mesh(row, offset + 1),
                                  mesh(row, offset + 2));
      if (!point.allFinite()) {
        throw std::runtime_error("NURBS 三角面包含非有限坐标");
      }
      triangles.push_back(point);
    }
  }
  return triangles;
}

std::vector<Eigen::Vector3d> trimMeshTriangles(
    const std::vector<Eigen::Vector3d>& triangles, const PatchInput& input) {
  if (!input.trim_enabled) {
    return triangles;
  }
  const Eigen::Vector3d axis = input.trim_axis.normalized();
  const Eigen::Vector3d center_dir = input.trim_center_dir.normalized();

  auto signedDistance = [&](const Eigen::Vector3d& point) {
    const Eigen::Vector3d delta = point - input.trim_origin;
    const Eigen::Vector3d radial = delta - delta.dot(axis) * axis;
    return radial.dot(center_dir);
  };

  auto appendClippedPolygon = [](const std::vector<Eigen::Vector3d>& polygon,
                                 std::vector<Eigen::Vector3d>& output) {
    if (polygon.size() < 3) return;
    for (std::size_t index = 1; index + 1 < polygon.size(); ++index) {
      const Eigen::Vector3d& first = polygon[0];
      const Eigen::Vector3d& second = polygon[index];
      const Eigen::Vector3d& third = polygon[index + 1];
      if ((second - first).cross(third - first).squaredNorm() > 1.0e-18) {
        output.push_back(first);
        output.push_back(second);
        output.push_back(third);
      }
    }
  };

  std::vector<Eigen::Vector3d> trimmed;
  trimmed.reserve(triangles.size());
  for (std::size_t index = 0; index < triangles.size(); index += 3) {
    const Eigen::Vector3d vertices[3] = {triangles[index], triangles[index + 1],
                                         triangles[index + 2]};
    std::vector<Eigen::Vector3d> polygon;
    polygon.reserve(4);
    for (int vertex = 0; vertex < 3; ++vertex) {
      const Eigen::Vector3d& current = vertices[vertex];
      const Eigen::Vector3d& next = vertices[(vertex + 1) % 3];
      const double current_distance = signedDistance(current);
      const double next_distance = signedDistance(next);
      const bool current_inside = current_distance >= -1.0e-10;
      const bool next_inside = next_distance >= -1.0e-10;
      if (current_inside != next_inside) {
        const double denominator = current_distance - next_distance;
        if (std::abs(denominator) > 1.0e-15) {
          const double ratio = std::clamp(current_distance / denominator, 0.0, 1.0);
          polygon.push_back(current + ratio * (next - current));
        }
      }
      if (next_inside) {
        polygon.push_back(next);
      }
    }
    appendClippedPolygon(polygon, trimmed);
  }
  if (trimmed.empty()) {
    throw std::runtime_error("按半周角度裁剪后没有剩余三角面: " + input.id);
  }
  return trimmed;
}

void writeBinaryStl(const boost::filesystem::path& output_file,
                    const std::vector<Eigen::Vector3d>& triangles,
                    const std::string& label) {
  if (triangles.size() % 3 != 0 ||
      triangles.size() / 3 > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("STL 三角面数量无效: " + output_file.string());
  }
  boost::filesystem::create_directories(output_file.parent_path());
  std::ofstream output(output_file.string(), std::ios::binary);
  if (!output) {
    throw std::runtime_error("无法创建 STL: " + output_file.string());
  }
  char header[80] = {};
  std::copy(label.begin(), label.begin() +
                         std::min<std::size_t>(label.size(), sizeof(header)),
            header);
  output.write(header, sizeof(header));
  const std::uint32_t count = static_cast<std::uint32_t>(triangles.size() / 3);
  output.write(reinterpret_cast<const char*>(&count), sizeof(count));
  for (std::size_t index = 0; index < triangles.size(); index += 3) {
    const Eigen::Vector3d& first = triangles[index];
    const Eigen::Vector3d& second = triangles[index + 1];
    const Eigen::Vector3d& third = triangles[index + 2];
    Eigen::Vector3d normal = (second - first).cross(third - first);
    if (normal.squaredNorm() > 1.0e-24) normal.normalize();
    const float normal_values[3] = {static_cast<float>(normal.x()),
                                    static_cast<float>(normal.y()),
                                    static_cast<float>(normal.z())};
    output.write(reinterpret_cast<const char*>(normal_values), sizeof(normal_values));
    for (const auto& point : {first, second, third}) {
      const float values[3] = {static_cast<float>(point.x()),
                               static_cast<float>(point.y()),
                               static_cast<float>(point.z())};
      output.write(reinterpret_cast<const char*>(values), sizeof(values));
    }
    const std::uint16_t attribute = 0;
    output.write(reinterpret_cast<const char*>(&attribute), sizeof(attribute));
  }
  if (!output) {
    throw std::runtime_error("写入 STL 失败: " + output_file.string());
  }
}

using SeamSample = std::pair<double, Eigen::Vector3d>;

struct SeamCurves {
  std::vector<SeamSample> negative;
  std::vector<SeamSample> positive;
};

std::vector<SeamSample> mergeSeamSamples(std::vector<SeamSample> samples) {
  std::sort(samples.begin(), samples.end(),
            [](const SeamSample& first, const SeamSample& second) {
              return first.first < second.first;
            });
  std::vector<SeamSample> unique;
  for (const auto& sample : samples) {
    if (!unique.empty() && std::abs(unique.back().first - sample.first) <= 1.0e-5) {
      unique.back().second = (unique.back().second + sample.second) * 0.5;
      unique.back().first = (unique.back().first + sample.first) * 0.5;
    } else {
      unique.push_back(sample);
    }
  }
  return unique;
}

SeamCurves collectSeamCurves(const FitResult& result,
                             const Eigen::Vector3d& origin,
                             const Eigen::Vector3d& axis,
                             const Eigen::Vector3d& plane_normal,
                             const Eigen::Vector3d& side_dir) {
  SeamCurves curves;
  if (!result.trim_enabled) return curves;
  for (const auto& point : result.mesh_triangles) {
    const Eigen::Vector3d delta = point - origin;
    const Eigen::Vector3d radial = delta - delta.dot(axis) * axis;
    const double signed_distance = radial.dot(plane_normal);
    if (std::abs(signed_distance) <= 1.0e-7) {
      auto& curve = radial.dot(side_dir) >= 0.0 ? curves.positive : curves.negative;
      curve.emplace_back(delta.dot(axis), point);
    }
  }
  curves.negative = mergeSeamSamples(std::move(curves.negative));
  curves.positive = mergeSeamSamples(std::move(curves.positive));
  return curves;
}

bool interpolateSeam(const std::vector<SeamSample>& curve, double axial,
                     Eigen::Vector3d& point) {
  if (curve.size() < 2 || axial < curve.front().first - 1.0e-6 ||
      axial > curve.back().first + 1.0e-6) {
    return false;
  }
  if (axial <= curve.front().first) {
    point = curve.front().second;
    return true;
  }
  if (axial >= curve.back().first) {
    point = curve.back().second;
    return true;
  }
  const auto iterator = std::lower_bound(
      curve.begin(), curve.end(), axial,
      [](const SeamSample& sample, double value) { return sample.first < value; });
  const SeamSample& second = *iterator;
  const SeamSample& first = *(iterator - 1);
  const double denominator = second.first - first.first;
  const double ratio = denominator > 1.0e-12
                           ? (axial - first.first) / denominator
                           : 0.0;
  point = first.second + ratio * (second.second - first.second);
  return true;
}

struct SeamPair {
  std::vector<SeamSample> first;
  std::vector<SeamSample> second;
  double common_min{0.0};
  double common_max{0.0};
};

SeamPair makeSeamPair(const std::vector<SeamSample>& first,
                      const std::vector<SeamSample>& second,
                      const std::string& name) {
  if (first.size() < 2 || second.size() < 2) {
    throw std::runtime_error("无法提取 " + name + " seam 的双侧边界");
  }
  SeamPair pair{first, second};
  pair.common_min = std::max(first.front().first, second.front().first);
  pair.common_max = std::min(first.back().first, second.back().first);
  if (pair.common_max - pair.common_min < 1.0e-4) {
    throw std::runtime_error(name + " seam 的轴向范围没有重叠");
  }
  return pair;
}

bool averageSeamPoint(const SeamPair& pair, double axial, Eigen::Vector3d& point) {
  Eigen::Vector3d first;
  Eigen::Vector3d second;
  if (!interpolateSeam(pair.first, axial, first) ||
      !interpolateSeam(pair.second, axial, second)) {
    return false;
  }
  point = (first + second) * 0.5;
  return point.allFinite();
}

std::vector<SeamSample> cropSeamCurve(const std::vector<SeamSample>& curve,
                                      double minimum, double maximum) {
  std::vector<SeamSample> cropped;
  Eigen::Vector3d endpoint;
  if (!interpolateSeam(curve, minimum, endpoint)) return cropped;
  cropped.emplace_back(minimum, endpoint);
  for (const auto& sample : curve) {
    if (sample.first > minimum + 1.0e-6 && sample.first < maximum - 1.0e-6) {
      cropped.push_back(sample);
    }
  }
  if (!interpolateSeam(curve, maximum, endpoint)) return {};
  cropped.emplace_back(maximum, endpoint);
  return cropped;
}

void appendSeamStrip(const SeamPair& pair,
                     std::vector<Eigen::Vector3d>& triangles) {
  const std::vector<SeamSample> first =
      cropSeamCurve(pair.first, pair.common_min, pair.common_max);
  const std::vector<SeamSample> second =
      cropSeamCurve(pair.second, pair.common_min, pair.common_max);
  if (first.size() < 2 || second.size() < 2) {
    throw std::runtime_error("seam 过渡带采样不足");
  }
  auto append = [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                    const Eigen::Vector3d& c) {
    if ((b - a).cross(c - a).squaredNorm() > 1.0e-18) {
      triangles.push_back(a);
      triangles.push_back(b);
      triangles.push_back(c);
    }
  };
  std::size_t first_index = 0;
  std::size_t second_index = 0;
  while (first_index + 1 < first.size() || second_index + 1 < second.size()) {
    const bool advance_first =
        second_index + 1 >= second.size() ||
        (first_index + 1 < first.size() &&
         first[first_index + 1].first <= second[second_index + 1].first);
    if (advance_first) {
      append(first[first_index].second, first[first_index + 1].second,
             second[second_index].second);
      ++first_index;
    } else {
      append(first[first_index].second, second[second_index + 1].second,
             second[second_index].second);
      ++second_index;
    }
  }
}

std::vector<Eigen::Vector3d> stitchPatchSeams(std::vector<FitResult>& results) {
  std::vector<Eigen::Vector3d> seam_triangles;
  if (results.size() < 2 || !results[0].trim_enabled ||
      !results[1].trim_enabled) {
    return seam_triangles;
  }
  const Eigen::Vector3d origin = results[0].trim_origin;
  const Eigen::Vector3d axis = results[0].trim_axis.normalized();
  const Eigen::Vector3d plane_normal = results[0].trim_center_dir.normalized();
  const Eigen::Vector3d side_dir = axis.cross(plane_normal).normalized();
  const SeamCurves first_curves =
      collectSeamCurves(results[0], origin, axis, plane_normal, side_dir);
  const SeamCurves second_curves =
      collectSeamCurves(results[1], origin, axis, plane_normal, side_dir);
  const SeamPair negative =
      makeSeamPair(first_curves.negative, second_curves.negative, "negative");
  const SeamPair positive =
      makeSeamPair(first_curves.positive, second_curves.positive, "positive");

  for (auto& result : results) {
    for (auto& point : result.mesh_triangles) {
      const Eigen::Vector3d delta = point - origin;
      const Eigen::Vector3d radial = delta - delta.dot(axis) * axis;
      const double signed_distance = radial.dot(plane_normal);
      const double axial = delta.dot(axis);
      if (std::abs(signed_distance) <= 1.0e-7) {
        const SeamPair& pair = radial.dot(side_dir) >= 0.0 ? positive : negative;
        if (axial < pair.common_min || axial > pair.common_max) continue;
        Eigen::Vector3d stitched;
        if (averageSeamPoint(pair, axial, stitched)) point = stitched;
      }
    }
  }

  const SeamCurves stitched_first =
      collectSeamCurves(results[0], origin, axis, plane_normal, side_dir);
  const SeamCurves stitched_second =
      collectSeamCurves(results[1], origin, axis, plane_normal, side_dir);
  appendSeamStrip(makeSeamPair(stitched_first.negative, stitched_second.negative,
                               "stitched negative"),
                  seam_triangles);
  appendSeamStrip(makeSeamPair(stitched_first.positive, stitched_second.positive,
                               "stitched positive"),
                  seam_triangles);
  return seam_triangles;
}

FitResult fitWithSurface(const PatchInput& input,
                         const boost::filesystem::path& output_dir,
                         const FitParameters& parameters) {
  boost::filesystem::create_directories(output_dir);
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = input.cloud;
  surface_reconstructor::Nurbs surface(cloud);
  surface.setFittingParams(parameters.interior_smoothness,
                           parameters.interior_weight,
                           parameters.boundary_smoothness,
                           parameters.boundary_weight);
  const int status = parameters.use_corners
                         ? surface.fitSurfaceByCorners(input.reference_normal)
                         : surface.fitSurface(input.reference_normal);
  if (status != 0 || !surface.isFitted()) {
    throw std::runtime_error("NURBS patch 拟合失败: " + input.id);
  }
  if (!surface.saveSurfaceAsStl((output_dir / "surface_untrimmed.stl").string(),
                                parameters.mesh_resolution)) {
    throw std::runtime_error("无法写入原始 patch STL: " + input.id);
  }
  const std::vector<Eigen::Vector3d> all_triangles =
      extractMeshTriangles(surface, parameters.mesh_resolution);
  const std::vector<Eigen::Vector3d> trimmed_triangles =
      trimMeshTriangles(all_triangles, input);
  writeBinaryStl(output_dir / "surface.stl", trimmed_triangles,
                 "Vacuum robot trimmed NURBS patch");
  writeUvOutputs(surface, parameters, output_dir);

  pcl::PointCloud<pcl::PointXYZ>::Ptr surface_samples(new pcl::PointCloud<pcl::PointXYZ>());
  const int resolution = std::max(12, parameters.uv_resolution);
  surface_samples->reserve(resolution * resolution);
  for (int row = 0; row < resolution; ++row) {
    for (int column = 0; column < resolution; ++column) {
      Eigen::Vector3d position;
      if (surface.getPos(static_cast<double>(column) / (resolution - 1),
                         static_cast<double>(row) / (resolution - 1), position) == 0 &&
          position.allFinite()) {
        surface_samples->emplace_back(position.x(), position.y(), position.z());
      }
    }
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(surface_samples);
  double squared_sum = 0.0;
  double maximum = 0.0;
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  for (const auto& point : *cloud) {
    if (tree.nearestKSearch(point, 1, indices, distances) == 1) {
      const double error = std::sqrt(distances.front());
      squared_sum += error * error;
      maximum = std::max(maximum, error);
    }
  }
  FitResult result;
  result.id = input.id;
  result.points = cloud->size();
  result.rms_error = std::sqrt(squared_sum / std::max<std::size_t>(1, cloud->size()));
  result.max_error = maximum;
  result.dense_samples = surface_samples;
  result.mesh_triangles = trimmed_triangles;
  result.trim_enabled = input.trim_enabled;
  result.trim_origin = input.trim_origin;
  result.trim_axis = input.trim_axis;
  result.trim_center_dir = input.trim_center_dir;
  result.overlap_projections.reserve(input.overlap_samples.size());
  for (const auto& sample : input.overlap_samples) {
    double u = 0.0;
    double v = 0.0;
    Eigen::Vector3d projection = Eigen::Vector3d::Constant(
        std::numeric_limits<double>::quiet_NaN());
    if (surface.getClosestPoint(sample, u, v) == 0 &&
        surface.getPos(u, v, projection) == 0 && projection.allFinite()) {
      result.overlap_projections.push_back(projection);
    } else {
      result.overlap_projections.push_back(
          Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()));
    }
  }
  return result;
}

}  // namespace

PreparedCloud preprocessPcd(const std::string& input,
                            const boost::filesystem::path& output_dir,
                            const PreprocessParameters& parameters) {
  Cloud::Ptr source(new Cloud());
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(input, *source) != 0) {
    throw std::runtime_error("无法读取 PCD: " + input);
  }
  PreparedCloud result;
  result.input_points = source->size();
  Cloud::Ptr current = finiteCopy(*source);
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
  result.cropped_points = current->size();
  if (parameters.voxel_leaf > 0.0) {
    Cloud::Ptr downsampled(new Cloud());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(current);
    voxel.setLeafSize(parameters.voxel_leaf, parameters.voxel_leaf, parameters.voxel_leaf);
    voxel.filter(*downsampled);
    current = downsampled;
  }
  if (parameters.sor_mean_k >= 2 && current->size() > 2) {
    Cloud::Ptr filtered(new Cloud());
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
    sor.setInputCloud(current);
    sor.setMeanK(std::min<int>(parameters.sor_mean_k, current->size() - 1));
    sor.setStddevMulThresh(parameters.sor_stddev);
    sor.filter(*filtered);
    current = filtered;
  }
  result.filtered_points = current->size();
  if (current->size() < 16) {
    throw std::runtime_error("PCD 预处理后有效点过少");
  }
  result.cloud = current;
  result.pca = calculatePca(*current);
  writeCloud(output_dir / "prepared.pcd", *current);

  if (parameters.mls_radius > 0.0) {
    pcl::PointCloud<pcl::PointNormal>::Ptr smoothed(new pcl::PointCloud<pcl::PointNormal>());
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
    pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;
    mls.setInputCloud(current);
    mls.setSearchMethod(tree);
    mls.setSearchRadius(parameters.mls_radius);
    mls.setPolynomialOrder(parameters.polynomial_order);
    mls.setComputeNormals(true);
    mls.process(*smoothed);
    result.smoothed_points = smoothed->size();
    if (pcl::io::savePCDFileBinary(
            (output_dir / "prepared_smoothed.pcd").string(), *smoothed) != 0) {
      throw std::runtime_error("无法写入 MLS 点云");
    }

    if (smoothed->size() >= 100 && parameters.gp3_radius > 0.0) {
      pcl::search::KdTree<pcl::PointNormal>::Ptr gp3_tree(
          new pcl::search::KdTree<pcl::PointNormal>());
      gp3_tree->setInputCloud(smoothed);
      pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp3;
      pcl::PolygonMesh mesh;
      gp3.setSearchRadius(parameters.gp3_radius);
      gp3.setMu(parameters.gp3_mu);
      gp3.setMaximumNearestNeighbors(parameters.gp3_neighbors);
      gp3.setMaximumSurfaceAngle(M_PI / 4.0);
      gp3.setMinimumAngle(M_PI / 18.0);
      gp3.setMaximumAngle(2.0 * M_PI / 3.0);
      gp3.setNormalConsistency(false);
      gp3.setInputCloud(smoothed);
      gp3.setSearchMethod(gp3_tree);
      gp3.reconstruct(mesh);
      result.triangles = mesh.polygons.size();
      if (pcl::io::saveVTKFile((output_dir / "prepared_mesh.vtk").string(), mesh) != 0) {
        throw std::runtime_error("无法写入 GP3 网格");
      }
    }
  }
  return result;
}

PreparedCloud sampleMeshSide(const std::string& input,
                             const boost::filesystem::path& output_dir,
                             const MeshParameters& parameters) {
  const std::vector<Triangle> triangles = loadBinaryStl(input, parameters.scale);
  PreparedCloud result;
  result.input_points = triangles.size() * 3;
  Cloud::Ptr all(new Cloud());
  for (const auto& triangle : triangles) {
    all->emplace_back(triangle.a.x(), triangle.a.y(), triangle.a.z());
    all->emplace_back(triangle.b.x(), triangle.b.y(), triangle.b.z());
    all->emplace_back(triangle.c.x(), triangle.c.y(), triangle.c.z());
  }
  result.pca = calculatePca(*all);
  std::size_t side_triangles = 0;
  result.cloud = sampleTriangles(triangles, result.pca.axis(),
                                 parameters.endcap_normal_threshold,
                                 parameters.sample_count, &side_triangles);
  result.cropped_points = result.cloud->size();
  result.filtered_points = result.cloud->size();
  result.smoothed_points = 0;
  boost::filesystem::create_directories(output_dir);
  writeCloud(output_dir / "mesh_side_samples.pcd", *result.cloud);
  std::ofstream report((output_dir / "mesh_sampling_report.md").string());
  report << "# 网格侧面采样报告\n\n"
         << "输入 STL：`" << input << "`。\n\n"
         << "STL 已按 `" << parameters.scale << "` 缩放；总三角面：`" << triangles.size()
         << "`；保留侧面三角面：`" << side_triangles << "`；采样点：`"
         << result.cloud->size() << "`。\n\n"
         << "端面筛选条件：`abs(normal dot PCA_axis) < "
         << parameters.endcap_normal_threshold << "`。本流程只拟合柱面侧向，不拟合前后端面。\n";
  return result;
}

std::vector<PatchInput> splitClosedSide(const PreparedCloud& input,
                                        double overlap_degrees) {
  if (overlap_degrees < 0.0 || overlap_degrees >= 90.0) {
    throw std::runtime_error("patch overlap 必须在 [0, 90) 度");
  }
  const Eigen::Vector3d axis = input.pca.axis().normalized();
  const Eigen::Vector3d basis_u = radialBasis(input.pca, 0);
  const Eigen::Vector3d basis_v = axis.cross(basis_u).normalized();
  const double fit_half_width = 0.5 * kPi + overlap_degrees * kPi / 360.0;
  std::vector<PatchInput> patches(2);
  patches[0].id = "patch_0";
  patches[1].id = "patch_1";
  patches[0].reference_normal = basis_u;
  patches[1].reference_normal = -basis_u;
  // 拟合输入保留 seam 两侧的重叠数据；输出裁剪回两个不重叠的半周。
  patches[0].trim_enabled = true;
  patches[1].trim_enabled = true;
  for (auto& patch : patches) {
    patch.trim_origin = input.pca.centroid;
    patch.trim_axis = axis;
    patch.trim_basis_u = basis_u;
    patch.trim_basis_v = basis_v;
    patch.trim_half_width = 0.5 * kPi;
  }
  patches[0].trim_center_angle = 0.0;
  patches[1].trim_center_angle = kPi;
  patches[0].trim_center_dir = basis_u;
  patches[1].trim_center_dir = -basis_u;
  for (const auto& point : *input.cloud) {
    const Eigen::Vector3d value(point.x, point.y, point.z);
    const Eigen::Vector3d radial = value - input.pca.centroid -
                                   (value - input.pca.centroid).dot(axis) * axis;
    const double angle = std::atan2(radial.dot(basis_v), radial.dot(basis_u));
    const bool in_patch_0 = angularDistance(angle, 0.0) <= fit_half_width;
    const bool in_patch_1 = angularDistance(angle, kPi) <= fit_half_width;
    if (in_patch_0) {
      patches[0].cloud->push_back(point);
    }
    if (in_patch_1) {
      patches[1].cloud->push_back(point);
    }
    if (in_patch_0 && in_patch_1) {
      patches[0].overlap_samples.push_back(value);
      patches[1].overlap_samples.push_back(value);
    }
  }
  for (const auto& patch : patches) {
    if (patch.cloud->size() < 16) {
      throw std::runtime_error("闭合侧面分片点数过少: " + patch.id);
    }
  }
  return patches;
}

FitResult fitPatch(const PatchInput& input,
                   const boost::filesystem::path& output_dir,
                   const FitParameters& parameters) {
  boost::filesystem::create_directories(output_dir);
  writeCloud(output_dir / "input.pcd", *input.cloud);
  return fitWithSurface(input, output_dir, parameters);
}

void writeCombinedSurface(const std::vector<FitResult>& results,
                          const boost::filesystem::path& output_file) {
  std::vector<FitResult> stitched_results = results;
  const std::vector<Eigen::Vector3d> seam_triangles =
      stitchPatchSeams(stitched_results);

  std::size_t triangle_count = 0;
  for (const auto& result : stitched_results) {
    if (result.mesh_triangles.size() % 3 != 0) {
      throw std::runtime_error("patch 三角面数量不是 3 的倍数: " + result.id);
    }
    triangle_count += result.mesh_triangles.size() / 3;
  }
  triangle_count += seam_triangles.size() / 3;
  if (triangle_count > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("组合 STL 三角面数量超过二进制 STL 上限");
  }

  for (const auto& result : stitched_results) {
    writeBinaryStl(output_file.parent_path() / result.id / "surface.stl",
                   result.mesh_triangles, "Vacuum robot stitched NURBS patch");
  }

  std::vector<Eigen::Vector3d> combined_triangles;
  combined_triangles.reserve(triangle_count * 3);
  for (const auto& result : stitched_results) {
    combined_triangles.insert(combined_triangles.end(), result.mesh_triangles.begin(),
                              result.mesh_triangles.end());
  }
  combined_triangles.insert(combined_triangles.end(), seam_triangles.begin(),
                            seam_triangles.end());
  writeBinaryStl(output_file, combined_triangles,
                 "Vacuum robot stitched combined NURBS surface");
}

void writeRunMetrics(const std::string& input,
                     const std::string& input_type,
                     const PreparedCloud& prepared,
                     const FitParameters& fit_parameters,
                     const std::vector<FitResult>& results,
                     double overlap_degrees,
                     const boost::filesystem::path& output_dir) {
  std::ofstream yaml((output_dir / "fit_metrics.yaml").string());
  yaml << std::fixed << std::setprecision(8)
       << "input: " << input << "\ninput_type: " << input_type << "\n"
       << "points:\n  input: " << prepared.input_points
       << "\n  cropped: " << prepared.cropped_points
       << "\n  filtered: " << prepared.filtered_points
       << "\n  smoothed: " << prepared.smoothed_points << "\n"
       << "pca_axis: [" << prepared.pca.axis().x() << ", " << prepared.pca.axis().y()
       << ", " << prepared.pca.axis().z() << "]\n"
       << "fit:\n  interior_smoothness: " << fit_parameters.interior_smoothness
       << "\n  interior_weight: " << fit_parameters.interior_weight
       << "\n  boundary_smoothness: " << fit_parameters.boundary_smoothness
       << "\n  boundary_weight: " << fit_parameters.boundary_weight
       << "\n  uv_resolution: " << fit_parameters.uv_resolution
       << "\n  mesh_resolution: " << fit_parameters.mesh_resolution
       << "\nclosed_side:\n  overlap_degrees: " << overlap_degrees << "\n  patches:\n";
  for (const auto& result : results) {
    yaml << "    - id: " << result.id << "\n      points: " << result.points
         << "\n      rms_error_m: " << result.rms_error
         << "\n      max_error_m: " << result.max_error << "\n";
  }

  double seam_rms = 0.0;
  double seam_max = 0.0;
  std::size_t seam_count = 0;
  if (results.size() >= 2 &&
      results[0].overlap_projections.size() == results[1].overlap_projections.size()) {
    double squared_sum = 0.0;
    for (std::size_t index = 0; index < results[0].overlap_projections.size(); ++index) {
      const Eigen::Vector3d& first = results[0].overlap_projections[index];
      const Eigen::Vector3d& second = results[1].overlap_projections[index];
      if (!first.allFinite() || !second.allFinite()) continue;
      const double error = (first - second).norm();
      squared_sum += error * error;
      seam_max = std::max(seam_max, error);
      ++seam_count;
    }
    if (seam_count > 0) {
      seam_rms = std::sqrt(squared_sum / seam_count);
    }
  }
  yaml << "seam:\n  approximate_rms_error_m: " << seam_rms
       << "\n  approximate_max_error_m: " << seam_max
       << "\n  samples: " << seam_count << "\n";

  std::ofstream report((output_dir / "拟合实验报告.md").string());
  report << "# 曲面拟合实验报告\n\n"
         << "输入类型：`" << input_type << "`。输入：`" << input << "`。\n\n"
         << "本次闭合侧面采用两个带重叠区的开放 NURBS patch，不创建前后端面。"
         << "重叠角度：`" << overlap_degrees << "` 度。\n\n"
         << "| Patch | 点数 | 采样 RMS 误差(m) | 采样最大误差(m) |\n"
         << "| --- | ---: | ---: | ---: |\n";
  for (const auto& result : results) {
    report << "| " << result.id << " | " << result.points << " | "
           << result.rms_error << " | " << result.max_error << " |\n";
  }
  report << "\nPatch 间稠密采样的近似接缝 RMS 误差：`" << seam_rms
         << " m`，最大误差：`" << seam_max << " m`。该指标用于比较两个 patch "
         << "在重叠区域附近的一致性，不代表已经完成拓扑焊接。\n\n"
         << "PCA 主轴：`[" << prepared.pca.axis().x() << ", " << prepared.pca.axis().y()
         << ", " << prepared.pca.axis().z() << "]`。这里的 patch 误差是输入采样点到 "
         << "NURBS 规则 UV 栅格的近似最近距离，不等同于 CAD 误差。\n";
}

}  // namespace surface_fitting_adapter
