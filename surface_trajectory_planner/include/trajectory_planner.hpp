#ifndef SURFACE_TRAJECTORY_PLANNER_HPP_
#define SURFACE_TRAJECTORY_PLANNER_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace surface_trajectory_planner {

struct PlannerConfig {
  std::filesystem::path patch_0_csv;
  std::filesystem::path patch_1_csv;
  std::filesystem::path output_dir;

  std::optional<Eigen::Vector3d> origin_override;
  std::optional<Eigen::Vector3d> axis_override;
  std::optional<Eigen::Vector3d> radial_reference_override;
  bool reverse_axis{false};

  std::optional<double> s_min;
  std::optional<double> s_max;
  double axial_spacing{1.0};
  int ring_count{0};
  int angular_samples{180};
  double seam_angle{-1.5707963267948966};
  double seam_blend_degrees{5.0};

  double speed{0.1};
  double sample_period{0.1};
  int interpolation_neighbors{8};

  Eigen::Vector3d body_translation{Eigen::Vector3d::Zero()};
  Eigen::Vector3d body_rpy{Eigen::Vector3d::Zero()};
};

struct SurfaceFrame {
  Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d x_axis{Eigen::Vector3d::UnitX()};
  Eigen::Vector3d y_axis{Eigen::Vector3d::UnitY()};
  Eigen::Vector3d z_axis{Eigen::Vector3d::UnitZ()};
};

struct SurfaceSample {
  int patch_id{0};
  double u{0.0};
  double v{0.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  double s{0.0};
  double theta{0.0};
};

struct TrajectoryPoint {
  std::size_t index{0};
  int ring_index{0};
  int patch_id{0};
  double blend_weight_patch_1{0.0};
  double s{0.0};
  double theta{0.0};
  double u{0.0};
  double v{0.0};
  Eigen::Vector3d contact_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tangent{Eigen::Vector3d::UnitX()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  Eigen::Quaterniond contact_orientation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d body_position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond body_orientation{Eigen::Quaterniond::Identity()};
  double speed{0.0};
  double time_from_start{0.0};
};

PlannerConfig loadConfig(const std::filesystem::path& path);

class SurfaceTrajectoryPlanner {
 public:
  explicit SurfaceTrajectoryPlanner(PlannerConfig config);

  void run();

 private:
  PlannerConfig config_;
  SurfaceFrame frame_;
  std::vector<SurfaceSample> all_samples_;
  std::vector<SurfaceSample> patch_samples_[2];
  std::vector<TrajectoryPoint> trajectory_;

  void loadSamples();
  void buildSurfaceFrame();
  void parameterizeAndFilterSamples();
  void generateTrajectory();
  void buildPosesAndTiming();
  void writeOutputs() const;
};

}  // namespace surface_trajectory_planner

#endif  // SURFACE_TRAJECTORY_PLANNER_HPP_
