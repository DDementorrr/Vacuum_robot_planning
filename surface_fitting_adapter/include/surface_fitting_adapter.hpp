#ifndef SURFACE_FITTING_ADAPTER_HPP_
#define SURFACE_FITTING_ADAPTER_HPP_

#include <Eigen/Dense>
#include <boost/filesystem/path.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstddef>
#include <string>
#include <vector>

namespace surface_fitting_adapter {

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct FitParameters {
  double interior_smoothness{0.1};
  double interior_weight{1.0};
  double boundary_smoothness{0.1};
  double boundary_weight{0.0};
  int uv_resolution{50};
  int mesh_resolution{80};
  bool use_corners{true};
};

struct PreprocessParameters {
  bool crop_enabled{false};
  Eigen::Vector3f crop_min{Eigen::Vector3f::Constant(-1.0e6F)};
  Eigen::Vector3f crop_max{Eigen::Vector3f::Constant(1.0e6F)};
  double voxel_leaf{0.0};
  int sor_mean_k{0};
  double sor_stddev{1.0};
  bool remove_dominant_plane{true};
  double plane_distance_threshold{0.03};
  int plane_max_iterations{200};
  double plane_min_inlier_ratio{0.15};
  Eigen::Vector3d gravity_axis{Eigen::Vector3d::UnitZ()};
  double plane_normal_cosine{0.85};
  double radius_search{0.0};
  int radius_min_neighbors{3};
  double mls_radius{0.0};
  int polynomial_order{2};
  double gp3_radius{0.0};
  double gp3_mu{2.5};
  int gp3_neighbors{100};
};

struct CloudCleanupReport {
  std::size_t input_points{0};
  std::size_t finite_points{0};
  std::size_t cropped_points{0};
  std::size_t voxel_points{0};
  std::size_t plane_inliers{0};
  std::size_t denoised_points{0};
  std::size_t output_points{0};
  bool plane_removed{false};
};

struct MeshParameters {
  double scale{0.001};
  std::size_t sample_count{30000};
  double endcap_normal_threshold{0.85};
  double patch_overlap_degrees{15.0};
};

struct PcaFrame {
  Eigen::Vector3d centroid{Eigen::Vector3d::Zero()};
  Eigen::Vector3d eigenvalues{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d eigenvectors{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d axis_hint{Eigen::Vector3d::Zero()};
  Eigen::Vector3d origin_hint{Eigen::Vector3d::Zero()};
  bool has_origin_hint{false};

  Eigen::Vector3d axis() const { return axis_hint.norm() > 0 ? axis_hint.normalized() : Eigen::Vector3d(eigenvectors.col(2)); }
  Eigen::Vector3d origin() const { return has_origin_hint ? origin_hint : centroid; }
};

struct PreparedCloud {
  Cloud::Ptr cloud{new Cloud()};
  PcaFrame pca;
  std::size_t input_points{0};
  std::size_t cropped_points{0};
  std::size_t filtered_points{0};
  std::size_t smoothed_points{0};
  std::size_t triangles{0};
};

struct PatchInput {
  std::string id;
  Cloud::Ptr cloud{new Cloud()};
  Eigen::Vector3d reference_normal{Eigen::Vector3d::UnitZ()};
  std::vector<Eigen::Vector3d> overlap_samples;
  bool trim_enabled{false};
  Eigen::Vector3d trim_origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d trim_axis{Eigen::Vector3d::UnitX()};
  Eigen::Vector3d trim_basis_u{Eigen::Vector3d::UnitY()};
  Eigen::Vector3d trim_basis_v{Eigen::Vector3d::UnitZ()};
  Eigen::Vector3d trim_center_dir{Eigen::Vector3d::UnitY()};
  double trim_center_angle{0.0};
  double trim_half_width{0.5 * 3.14159265358979323846};
};

struct FitResult {
  std::string id;
  std::size_t points{0};
  double rms_error{0.0};
  double max_error{0.0};
  Cloud::Ptr dense_samples{new Cloud()};
  std::vector<Eigen::Vector3d> overlap_projections;
  std::vector<Eigen::Vector3d> mesh_triangles;
  bool trim_enabled{false};
  Eigen::Vector3d trim_origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d trim_axis{Eigen::Vector3d::UnitX()};
  Eigen::Vector3d trim_center_dir{Eigen::Vector3d::UnitY()};
};

PreparedCloud preprocessPcd(const std::string& input,
                            const boost::filesystem::path& output_dir,
                            const PreprocessParameters& parameters);

Cloud::Ptr cleanPointCloud(const Cloud& source,
                           const boost::filesystem::path& output_dir,
                           const PreprocessParameters& parameters,
                           CloudCleanupReport* report);

PreparedCloud sampleMeshSide(const std::string& input,
                             const boost::filesystem::path& output_dir,
                             const MeshParameters& parameters);

std::vector<PatchInput> splitClosedSide(const PreparedCloud& input,
                                        double overlap_degrees);

FitResult fitPatch(const PatchInput& input,
                   const boost::filesystem::path& output_dir,
                   const FitParameters& parameters);

void writeCombinedSurface(const std::vector<FitResult>& results,
                          const boost::filesystem::path& output_file);

void writeRunMetrics(const std::string& input,
                     const std::string& input_type,
                     const PreparedCloud& prepared,
                     const FitParameters& fit_parameters,
                     const std::vector<FitResult>& results,
                     double overlap_degrees,
                     const boost::filesystem::path& output_dir);

}  // namespace surface_fitting_adapter

#endif  // SURFACE_FITTING_ADAPTER_HPP_
