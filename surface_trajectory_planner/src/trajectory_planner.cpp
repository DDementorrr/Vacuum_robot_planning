#include "trajectory_planner.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace surface_trajectory_planner {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::string trim(const std::string& value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1);
}

std::vector<std::string> split(const std::string& value, char delimiter) {
  std::vector<std::string> parts;
  std::stringstream stream(value);
  std::string part;
  while (std::getline(stream, part, delimiter)) parts.push_back(trim(part));
  return parts;
}

double wrapAngle(double angle) {
  while (angle <= -kPi) angle += 2.0 * kPi;
  while (angle > kPi) angle -= 2.0 * kPi;
  return angle;
}

double angularDistance(double first, double second) {
  return std::abs(wrapAngle(first - second));
}

double clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(upper, value));
}

Eigen::Vector3d parseVector(const std::string& value,
                            const std::string& key) {
  const auto parts = split(value, ',');
  if (parts.size() != 3) {
    throw std::runtime_error(key + " 必须包含三个逗号分隔的数值");
  }
  return Eigen::Vector3d(std::stod(parts[0]), std::stod(parts[1]),
                         std::stod(parts[2]));
}

bool parseBool(const std::string& value, const std::string& key) {
  if (value == "true" || value == "1") return true;
  if (value == "false" || value == "0") return false;
  throw std::runtime_error(key + " 必须为 true 或 false");
}

std::optional<double> parseOptionalDouble(const std::string& value) {
  if (value.empty() || value == "auto") return std::nullopt;
  return std::stod(value);
}

std::optional<Eigen::Vector3d> parseOptionalVector(
    const std::string& value, const std::string& key) {
  if (value.empty() || value == "auto") return std::nullopt;
  return parseVector(value, key);
}

std::map<std::string, std::string> readKeyValues(
    const std::filesystem::path& path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("无法打开配置文件: " + path.string());
  std::map<std::string, std::string> values;
  std::string line;
  int line_number = 0;
  while (std::getline(stream, line)) {
    ++line_number;
    const auto comment = line.find('#');
    if (comment != std::string::npos) line.erase(comment);
    line = trim(line);
    if (line.empty()) continue;
    const auto separator = line.find('=');
    if (separator == std::string::npos) {
      throw std::runtime_error("配置文件第 " + std::to_string(line_number) +
                               " 行缺少 =");
    }
    values[trim(line.substr(0, separator))] =
        trim(line.substr(separator + 1));
  }
  return values;
}

const std::string& required(const std::map<std::string, std::string>& values,
                            const std::string& key) {
  const auto iterator = values.find(key);
  if (iterator == values.end() || iterator->second.empty()) {
    throw std::runtime_error("配置缺少必填项: " + key);
  }
  return iterator->second;
}

template <typename Setter>
void setIfPresent(const std::map<std::string, std::string>& values,
                  const std::string& key, Setter setter) {
  const auto iterator = values.find(key);
  if (iterator != values.end()) setter(iterator->second);
}

std::vector<SurfaceSample> readUvCsv(const std::filesystem::path& path,
                                     int patch_id) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("无法打开 UV CSV: " + path.string());
  std::string line;
  if (!std::getline(stream, line) ||
      trim(line) != "u,v,x,y,z,nx,ny,nz") {
    throw std::runtime_error("UV CSV 表头不符合接口约定: " + path.string());
  }

  std::vector<SurfaceSample> samples;
  std::size_t line_number = 1;
  while (std::getline(stream, line)) {
    ++line_number;
    if (trim(line).empty()) continue;
    const auto fields = split(line, ',');
    if (fields.size() != 8) {
      throw std::runtime_error(path.string() + " 第 " +
                               std::to_string(line_number) + " 行字段数错误");
    }
    SurfaceSample sample;
    sample.patch_id = patch_id;
    sample.u = std::stod(fields[0]);
    sample.v = std::stod(fields[1]);
    sample.position = Eigen::Vector3d(std::stod(fields[2]), std::stod(fields[3]),
                                      std::stod(fields[4]));
    sample.normal = Eigen::Vector3d(std::stod(fields[5]), std::stod(fields[6]),
                                    std::stod(fields[7]));
    if (!sample.position.allFinite() || !sample.normal.allFinite() ||
        !std::isfinite(sample.u) || !std::isfinite(sample.v)) {
      throw std::runtime_error(path.string() + " 包含非有限数值");
    }
    samples.push_back(sample);
  }
  if (samples.size() < 16) {
    throw std::runtime_error("UV CSV 采样点过少: " + path.string());
  }
  return samples;
}

double quantile(std::vector<double> values, double probability) {
  if (values.empty()) throw std::runtime_error("无法计算空序列分位数");
  std::sort(values.begin(), values.end());
  const double position = probability * static_cast<double>(values.size() - 1);
  const auto lower = static_cast<std::size_t>(std::floor(position));
  const auto upper = static_cast<std::size_t>(std::ceil(position));
  const double fraction = position - static_cast<double>(lower);
  return values[lower] * (1.0 - fraction) + values[upper] * fraction;
}

struct InterpolatedSample {
  int patch_id{0};
  double blend_weight_patch_1{0.0};
  double u{0.0};
  double v{0.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
};

InterpolatedSample interpolatePatch(const std::vector<SurfaceSample>& samples,
                                    int patch_id, double target_s,
                                    double target_theta, int neighbors,
                                    double mean_radius,
                                    const SurfaceFrame& frame) {
  struct Candidate {
    double distance_squared;
    const SurfaceSample* sample;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(samples.size());
  for (const auto& sample : samples) {
    const double ds = sample.s - target_s;
    const double dtheta = angularDistance(sample.theta, target_theta);
    candidates.push_back(
        {ds * ds + std::pow(mean_radius * dtheta, 2), &sample});
  }
  const int count = std::min<int>(neighbors, candidates.size());
  std::partial_sort(candidates.begin(), candidates.begin() + count,
                    candidates.end(), [](const Candidate& first,
                                         const Candidate& second) {
                      return first.distance_squared < second.distance_squared;
                    });

  double weight_sum = 0.0;
  InterpolatedSample output;
  output.patch_id = patch_id;
  output.position.setZero();
  output.normal.setZero();
  for (int index = 0; index < count; ++index) {
    const double weight = 1.0 / (candidates[index].distance_squared + 1.0e-10);
    const auto& sample = *candidates[index].sample;
    output.u += weight * sample.u;
    output.v += weight * sample.v;
    output.position += weight * sample.position;
    output.normal += weight * sample.normal;
    weight_sum += weight;
  }
  output.u /= weight_sum;
  output.v /= weight_sum;
  output.position /= weight_sum;
  output.normal /= weight_sum;
  if (output.normal.norm() < 1.0e-9) {
    throw std::runtime_error("插值法向量退化");
  }
  output.normal.normalize();
  const Eigen::Vector3d delta = output.position - frame.origin;
  const Eigen::Vector3d radial = delta - delta.dot(frame.z_axis) * frame.z_axis;
  if (output.normal.dot(radial) < 0.0) output.normal = -output.normal;
  return output;
}

InterpolatedSample blendSamples(const InterpolatedSample& patch_0,
                                const InterpolatedSample& patch_1,
                                double patch_1_weight,
                                const SurfaceFrame& frame) {
  const double patch_0_weight = 1.0 - patch_1_weight;
  InterpolatedSample output;
  output.patch_id = patch_1_weight > 0.5 ? 1 : 0;
  output.blend_weight_patch_1 = patch_1_weight;
  const auto& dominant = output.patch_id == 0 ? patch_0 : patch_1;
  output.u = dominant.u;
  output.v = dominant.v;
  output.position = patch_0_weight * patch_0.position +
                    patch_1_weight * patch_1.position;
  output.normal = patch_0_weight * patch_0.normal +
                  patch_1_weight * patch_1.normal;
  output.normal.normalize();
  const Eigen::Vector3d delta = output.position - frame.origin;
  const Eigen::Vector3d radial = delta - delta.dot(frame.z_axis) * frame.z_axis;
  if (output.normal.dot(radial) < 0.0) output.normal = -output.normal;
  return output;
}

Eigen::Matrix3d rpyMatrix(const Eigen::Vector3d& rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

void writeVector(std::ostream& stream, const Eigen::Vector3d& value) {
  stream << '[' << value.x() << ", " << value.y() << ", " << value.z() << ']';
}

}  // namespace

PlannerConfig loadConfig(const std::filesystem::path& path) {
  const auto values = readKeyValues(path);
  PlannerConfig config;
  config.patch_0_csv = required(values, "patch_0_csv");
  config.patch_1_csv = required(values, "patch_1_csv");
  config.output_dir = required(values, "output_dir");

  setIfPresent(values, "origin", [&](const std::string& value) {
    config.origin_override = parseOptionalVector(value, "origin");
  });
  setIfPresent(values, "axis", [&](const std::string& value) {
    config.axis_override = parseOptionalVector(value, "axis");
  });
  setIfPresent(values, "radial_reference", [&](const std::string& value) {
    config.radial_reference_override =
        parseOptionalVector(value, "radial_reference");
  });
  setIfPresent(values, "reverse_axis", [&](const std::string& value) {
    config.reverse_axis = parseBool(value, "reverse_axis");
  });
  setIfPresent(values, "s_min", [&](const std::string& value) {
    config.s_min = parseOptionalDouble(value);
  });
  setIfPresent(values, "s_max", [&](const std::string& value) {
    config.s_max = parseOptionalDouble(value);
  });
  setIfPresent(values, "axial_spacing", [&](const std::string& value) {
    config.axial_spacing = std::stod(value);
  });
  setIfPresent(values, "ring_count", [&](const std::string& value) {
    config.ring_count = std::stoi(value);
  });
  setIfPresent(values, "angular_samples", [&](const std::string& value) {
    config.angular_samples = std::stoi(value);
  });
  setIfPresent(values, "seam_angle", [&](const std::string& value) {
    config.seam_angle = std::stod(value);
  });
  setIfPresent(values, "seam_blend_degrees", [&](const std::string& value) {
    config.seam_blend_degrees = std::stod(value);
  });
  setIfPresent(values, "speed", [&](const std::string& value) {
    config.speed = std::stod(value);
  });
  setIfPresent(values, "sample_period", [&](const std::string& value) {
    config.sample_period = std::stod(value);
  });
  setIfPresent(values, "interpolation_neighbors", [&](const std::string& value) {
    config.interpolation_neighbors = std::stoi(value);
  });
  setIfPresent(values, "body_translation", [&](const std::string& value) {
    config.body_translation = parseVector(value, "body_translation");
  });
  setIfPresent(values, "body_rpy", [&](const std::string& value) {
    config.body_rpy = parseVector(value, "body_rpy");
  });

  if (config.axial_spacing <= 0.0 || config.ring_count < 0 ||
      config.angular_samples < 24 || config.seam_blend_degrees < 0.0 ||
      config.seam_blend_degrees >= 10.0 || config.speed <= 0.0 ||
      config.sample_period <= 0.0 || config.interpolation_neighbors < 1) {
    throw std::runtime_error("轨迹参数越界，请检查间距、环数、采样和速度设置");
  }
  return config;
}

SurfaceTrajectoryPlanner::SurfaceTrajectoryPlanner(PlannerConfig config)
    : config_(std::move(config)) {}

void SurfaceTrajectoryPlanner::run() {
  loadSamples();
  buildSurfaceFrame();
  parameterizeAndFilterSamples();
  generateTrajectory();
  buildPosesAndTiming();
  writeOutputs();
}

void SurfaceTrajectoryPlanner::loadSamples() {
  auto patch_0 = readUvCsv(config_.patch_0_csv, 0);
  auto patch_1 = readUvCsv(config_.patch_1_csv, 1);
  all_samples_.reserve(patch_0.size() + patch_1.size());
  all_samples_.insert(all_samples_.end(), patch_0.begin(), patch_0.end());
  all_samples_.insert(all_samples_.end(), patch_1.begin(), patch_1.end());
}

void SurfaceTrajectoryPlanner::buildSurfaceFrame() {
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto& sample : all_samples_) centroid += sample.position;
  centroid /= static_cast<double>(all_samples_.size());
  frame_.origin = config_.origin_override.value_or(centroid);

  if (config_.axis_override) {
    frame_.z_axis = config_.axis_override->normalized();
  } else {
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& sample : all_samples_) {
      const Eigen::Vector3d delta = sample.position - centroid;
      covariance += delta * delta.transpose();
    }
    covariance /= static_cast<double>(all_samples_.size());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success) {
      throw std::runtime_error("曲面主轴 PCA 求解失败");
    }
    frame_.z_axis = solver.eigenvectors().col(2).normalized();
  }

  Eigen::Index dominant = 0;
  frame_.z_axis.cwiseAbs().maxCoeff(&dominant);
  if (frame_.z_axis[dominant] < 0.0) frame_.z_axis = -frame_.z_axis;
  if (config_.reverse_axis) frame_.z_axis = -frame_.z_axis;

  Eigen::Vector3d radial_reference = Eigen::Vector3d::Zero();
  if (config_.radial_reference_override) {
    radial_reference = *config_.radial_reference_override;
  } else {
    for (const auto& sample : all_samples_) {
      if (sample.patch_id != 0) continue;
      const Eigen::Vector3d delta = sample.position - frame_.origin;
      radial_reference +=
          delta - delta.dot(frame_.z_axis) * frame_.z_axis;
    }
  }
  radial_reference -=
      radial_reference.dot(frame_.z_axis) * frame_.z_axis;
  if (radial_reference.norm() < 1.0e-6) {
    throw std::runtime_error("无法由 patch_0 建立径向参考轴");
  }
  frame_.x_axis = radial_reference.normalized();
  frame_.y_axis = frame_.z_axis.cross(frame_.x_axis).normalized();
  frame_.x_axis = frame_.y_axis.cross(frame_.z_axis).normalized();
}

void SurfaceTrajectoryPlanner::parameterizeAndFilterSamples() {
  const double blend = config_.seam_blend_degrees * kPi / 180.0;
  const double half_width = 0.5 * kPi + blend;
  for (auto sample : all_samples_) {
    const Eigen::Vector3d delta = sample.position - frame_.origin;
    sample.s = delta.dot(frame_.z_axis);
    const Eigen::Vector3d radial =
        delta - sample.s * frame_.z_axis;
    sample.theta = std::atan2(radial.dot(frame_.y_axis),
                              radial.dot(frame_.x_axis));
    const double center = sample.patch_id == 0 ? 0.0 : kPi;
    if (angularDistance(sample.theta, center) <= half_width) {
      patch_samples_[sample.patch_id].push_back(sample);
    }
  }
  if (patch_samples_[0].size() < 100 || patch_samples_[1].size() < 100) {
    throw std::runtime_error("过滤外延区域后 patch 有效采样不足");
  }
}

void SurfaceTrajectoryPlanner::generateTrajectory() {
  std::vector<double> available_s;
  double mean_radius = 0.0;
  std::size_t radius_count = 0;
  for (const auto& patch : patch_samples_) {
    for (const auto& sample : patch) {
      available_s.push_back(sample.s);
      const Eigen::Vector3d delta = sample.position - frame_.origin;
      mean_radius +=
          (delta - delta.dot(frame_.z_axis) * frame_.z_axis).norm();
      ++radius_count;
    }
  }
  mean_radius /= static_cast<double>(radius_count);
  const double s_min = config_.s_min.value_or(quantile(available_s, 0.02));
  const double s_max = config_.s_max.value_or(quantile(available_s, 0.98));
  if (!(s_min < s_max)) throw std::runtime_error("s_min 必须小于 s_max");

  std::vector<double> ring_s;
  if (config_.ring_count > 0) {
    if (config_.ring_count == 1) {
      ring_s.push_back(0.5 * (s_min + s_max));
    } else {
      for (int index = 0; index < config_.ring_count; ++index) {
        ring_s.push_back(s_min + (s_max - s_min) * index /
                                    static_cast<double>(config_.ring_count - 1));
      }
    }
  } else {
    for (double s = s_min; s <= s_max + 1.0e-9;
         s += config_.axial_spacing) {
      ring_s.push_back(s);
    }
  }
  if (ring_s.empty()) throw std::runtime_error("未生成任何轴向环");

  auto interpolate = [&](double s, double theta) {
    const double normalized_theta = wrapAngle(theta);
    const double threshold =
        std::max(1.0e-9, std::sin(config_.seam_blend_degrees * kPi / 180.0));
    const double patch_1_weight =
        clamp(0.5 - 0.5 * std::cos(normalized_theta) / threshold, 0.0, 1.0);
    const bool blend = patch_1_weight > 0.0 && patch_1_weight < 1.0;

    if (blend) {
      const auto patch_0 = interpolatePatch(
          patch_samples_[0], 0, s, normalized_theta,
          config_.interpolation_neighbors, mean_radius, frame_);
      const auto patch_1 = interpolatePatch(
          patch_samples_[1], 1, s, normalized_theta,
          config_.interpolation_neighbors, mean_radius, frame_);
      return blendSamples(patch_0, patch_1, patch_1_weight, frame_);
    }
    const int patch_id = patch_1_weight >= 0.5 ? 1 : 0;
    auto output = interpolatePatch(
        patch_samples_[patch_id], patch_id, s, normalized_theta,
        config_.interpolation_neighbors, mean_radius, frame_);
    output.blend_weight_patch_1 = static_cast<double>(patch_id);
    return output;
  };

  std::vector<TrajectoryPoint> geometric;
  for (std::size_t ring = 0; ring < ring_s.size(); ++ring) {
    const double direction = ring % 2 == 0 ? 1.0 : -1.0;
    const double ring_start_theta =
        config_.seam_angle + (ring % 2 == 0 ? 0.0 : 2.0 * kPi);
    const int first_angular_index = ring == 0 ? 0 : 1;
    for (int angular_index = first_angular_index;
         angular_index <= config_.angular_samples; ++angular_index) {
      const double theta = ring_start_theta +
                           direction * 2.0 * kPi * angular_index /
                               static_cast<double>(config_.angular_samples);
      const auto sample = interpolate(ring_s[ring], theta);
      TrajectoryPoint point;
      point.ring_index = static_cast<int>(ring);
      point.patch_id = sample.patch_id;
      point.blend_weight_patch_1 = sample.blend_weight_patch_1;
      point.s = ring_s[ring];
      point.theta = theta;
      point.u = sample.u;
      point.v = sample.v;
      point.contact_position = sample.position;
      point.normal = sample.normal;
      geometric.push_back(point);
    }

    if (ring + 1 < ring_s.size()) {
      const double connector_theta = ring_start_theta + direction * 2.0 * kPi;
      const double axial_distance = std::abs(ring_s[ring + 1] - ring_s[ring]);
      const int connector_steps = std::max(
          2, static_cast<int>(std::ceil(axial_distance /
                                       (config_.speed * config_.sample_period * 5.0))));
      for (int step = 1; step <= connector_steps; ++step) {
        const double fraction =
            static_cast<double>(step) / static_cast<double>(connector_steps);
        const double s = ring_s[ring] * (1.0 - fraction) +
                         ring_s[ring + 1] * fraction;
        const auto sample = interpolate(s, connector_theta);
        TrajectoryPoint point;
        point.ring_index = static_cast<int>(ring);
        point.patch_id = sample.patch_id;
        point.blend_weight_patch_1 = sample.blend_weight_patch_1;
        point.s = s;
        point.theta = connector_theta;
        point.u = sample.u;
        point.v = sample.v;
        point.contact_position = sample.position;
        point.normal = sample.normal;
        geometric.push_back(point);
      }
    }
  }

  std::vector<double> cumulative(geometric.size(), 0.0);
  for (std::size_t index = 1; index < geometric.size(); ++index) {
    cumulative[index] = cumulative[index - 1] +
                        (geometric[index].contact_position -
                         geometric[index - 1].contact_position)
                            .norm();
  }
  const double spacing = config_.speed * config_.sample_period;
  const double total_length = cumulative.back();
  std::size_t segment = 1;
  for (double distance = 0.0; distance < total_length; distance += spacing) {
    while (segment < cumulative.size() && cumulative[segment] < distance) {
      ++segment;
    }
    if (segment >= cumulative.size()) break;
    const double segment_length = cumulative[segment] - cumulative[segment - 1];
    const double fraction = segment_length > 1.0e-12
                                ? (distance - cumulative[segment - 1]) /
                                      segment_length
                                : 0.0;
    const auto& first = geometric[segment - 1];
    const auto& second = geometric[segment];
    TrajectoryPoint point;
    point.ring_index = fraction < 0.5 ? first.ring_index : second.ring_index;
    point.blend_weight_patch_1 =
        first.blend_weight_patch_1 * (1.0 - fraction) +
        second.blend_weight_patch_1 * fraction;
    point.patch_id = point.blend_weight_patch_1 > 0.5 ? 1 : 0;
    point.s = first.s * (1.0 - fraction) + second.s * fraction;
    point.theta = first.theta * (1.0 - fraction) + second.theta * fraction;
    const auto& dominant = point.patch_id == first.patch_id ? first : second;
    point.u = dominant.u;
    point.v = dominant.v;
    point.contact_position = first.contact_position * (1.0 - fraction) +
                             second.contact_position * fraction;
    point.normal =
        (first.normal * (1.0 - fraction) + second.normal * fraction).normalized();
    trajectory_.push_back(point);
  }
  trajectory_.push_back(geometric.back());
}

void SurfaceTrajectoryPlanner::buildPosesAndTiming() {
  if (trajectory_.size() < 3) throw std::runtime_error("离散轨迹点不足");
  const Eigen::Matrix3d contact_to_body = rpyMatrix(config_.body_rpy);
  for (std::size_t index = 0; index < trajectory_.size(); ++index) {
    auto& point = trajectory_[index];
    const Eigen::Vector3d before =
        trajectory_[index == 0 ? 0 : index - 1].contact_position;
    const Eigen::Vector3d after =
        trajectory_[index + 1 < trajectory_.size() ? index + 1 : index]
            .contact_position;
    Eigen::Vector3d tangent = after - before;
    tangent -= tangent.dot(point.normal) * point.normal;
    if (tangent.norm() < 1.0e-8) {
      tangent = frame_.z_axis - frame_.z_axis.dot(point.normal) * point.normal;
    }
    tangent.normalize();
    Eigen::Vector3d lateral = point.normal.cross(tangent).normalized();
    tangent = lateral.cross(point.normal).normalized();

    Eigen::Matrix3d world_from_contact;
    world_from_contact.col(0) = tangent;
    world_from_contact.col(1) = lateral;
    world_from_contact.col(2) = point.normal;
    point.tangent = tangent;
    point.contact_orientation = Eigen::Quaterniond(world_from_contact).normalized();
    point.body_position =
        point.contact_position + world_from_contact * config_.body_translation;
    point.body_orientation =
        Eigen::Quaterniond(world_from_contact * contact_to_body).normalized();
    point.index = index;
    point.speed = config_.speed;
    point.time_from_start = static_cast<double>(index) * config_.sample_period;
  }
}

void SurfaceTrajectoryPlanner::writeOutputs() const {
  std::filesystem::create_directories(config_.output_dir);
  const auto frame_path = config_.output_dir / "surface_frame.yaml";
  std::ofstream frame(frame_path);
  frame << std::fixed << std::setprecision(10);
  frame << "notation: world <- surface\norigin: ";
  writeVector(frame, frame_.origin);
  frame << "\nx_axis_radial: ";
  writeVector(frame, frame_.x_axis);
  frame << "\ny_axis_circumferential: ";
  writeVector(frame, frame_.y_axis);
  frame << "\nz_axis_main_axis: ";
  writeVector(frame, frame_.z_axis);
  frame << "\nbody_extrinsic:\n  notation: surface_contact <- base_link\n"
        << "  translation: ";
  writeVector(frame, config_.body_translation);
  frame << "\n  rpy: ";
  writeVector(frame, config_.body_rpy);
  frame << '\n';

  std::ofstream surface(config_.output_dir / "trajectory_surface.csv");
  std::ofstream world(config_.output_dir / "trajectory_world.csv");
  std::ofstream body(config_.output_dir / "trajectory_body.csv");
  surface << std::fixed << std::setprecision(10);
  world << std::fixed << std::setprecision(10);
  body << std::fixed << std::setprecision(10);
  surface << "index,ring_index,patch_id,blend_weight_patch_1,s,theta,u,v,"
             "surface_x,surface_y,surface_z,speed,time_from_start\n";
  world << "index,ring_index,patch_id,blend_weight_patch_1,s,theta,u,v,"
           "x,y,z,tx,ty,tz,nx,ny,nz,qx,qy,qz,qw,speed,time_from_start\n";
  body << "index,ring_index,patch_id,x,y,z,qx,qy,qz,qw,speed,"
          "time_from_start\n";

  for (const auto& point : trajectory_) {
    const Eigen::Vector3d relative = point.contact_position - frame_.origin;
    const Eigen::Vector3d surface_position(relative.dot(frame_.x_axis),
                                           relative.dot(frame_.y_axis), point.s);
    surface << point.index << ',' << point.ring_index << ',' << point.patch_id
            << ',' << point.blend_weight_patch_1 << ',' << point.s << ','
            << point.theta << ',' << point.u << ',' << point.v << ','
            << surface_position.x() << ',' << surface_position.y() << ','
            << surface_position.z() << ',' << point.speed << ','
            << point.time_from_start << '\n';
    world << point.index << ',' << point.ring_index << ',' << point.patch_id
          << ',' << point.blend_weight_patch_1 << ',' << point.s << ','
          << point.theta << ',' << point.u << ',' << point.v << ','
          << point.contact_position.x() << ',' << point.contact_position.y()
          << ',' << point.contact_position.z() << ',' << point.tangent.x()
          << ',' << point.tangent.y() << ',' << point.tangent.z() << ','
          << point.normal.x() << ',' << point.normal.y() << ','
          << point.normal.z() << ',' << point.contact_orientation.x() << ','
          << point.contact_orientation.y() << ','
          << point.contact_orientation.z() << ','
          << point.contact_orientation.w() << ',' << point.speed << ','
          << point.time_from_start << '\n';
    body << point.index << ',' << point.ring_index << ',' << point.patch_id
         << ',' << point.body_position.x() << ',' << point.body_position.y()
         << ',' << point.body_position.z() << ',' << point.body_orientation.x()
         << ',' << point.body_orientation.y() << ','
         << point.body_orientation.z() << ',' << point.body_orientation.w()
         << ',' << point.speed << ',' << point.time_from_start << '\n';
  }

  double length = 0.0;
  double max_step = 0.0;
  double max_normal_change = 0.0;
  int patch_switches = 0;
  for (std::size_t index = 1; index < trajectory_.size(); ++index) {
    const double step = (trajectory_[index].contact_position -
                         trajectory_[index - 1].contact_position)
                            .norm();
    length += step;
    max_step = std::max(max_step, step);
    max_normal_change = std::max(
        max_normal_change,
        std::acos(clamp(trajectory_[index].normal.dot(
                            trajectory_[index - 1].normal),
                        -1.0, 1.0)));
    if (trajectory_[index].patch_id != trajectory_[index - 1].patch_id) {
      ++patch_switches;
    }
  }
  int rings = 0;
  for (const auto& point : trajectory_) {
    rings = std::max(rings, point.ring_index + 1);
  }

  std::ofstream report(config_.output_dir / "轨迹生成验证报告.md");
  report << std::fixed << std::setprecision(6)
         << "# 曲面轨迹生成验证报告\n\n"
         << "## 输入与坐标系\n\n"
         << "- Patch 0：`" << config_.patch_0_csv.string() << "`\n"
         << "- Patch 1：`" << config_.patch_1_csv.string() << "`\n"
         << "- 曲面主轴定义为 `z_surface`，坐标系见 `surface_frame.yaml`。\n"
         << "- 机体外参采用 `surface_contact <- base_link` 记法。\n\n"
         << "## 轨迹结果\n\n"
         << "- 离散点数：`" << trajectory_.size() << "`\n"
         << "- 轴向环数：`" << rings << "`\n"
         << "- 轨迹总长度：`" << length << " m`\n"
         << "- 目标离散间距：`" << config_.speed * config_.sample_period
         << " m`\n"
         << "- 最大相邻点距离：`" << max_step << " m`\n"
         << "- 最大相邻法向变化：`" << max_normal_change * 180.0 / kPi
         << " deg`\n"
         << "- Patch 切换次数：`" << patch_switches << "`\n\n"
         << "## 说明\n\n"
         << "轨迹先在 `(s, theta)` 中生成，再映射到双 Patch 曲面。"
            "每个 Patch 只保留其有效半周及接缝混合带，未使用 NURBS 的错误外延区域。"
            "相邻轴向环采用相反环绕方向，并在统一接缝处通过轴向连接段构成连续蛇形路径。\n";
}

}  // namespace surface_trajectory_planner
