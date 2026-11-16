#include "surface_fitting_adapter.hpp"

#include <boost/filesystem.hpp>

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using surface_fitting_adapter::FitParameters;
using surface_fitting_adapter::MeshParameters;
using surface_fitting_adapter::PatchInput;
using surface_fitting_adapter::PreprocessParameters;

struct Options {
  std::string input;
  std::string input_type;
  std::string output_dir;
  bool closed_side{false};
  Eigen::Vector3d ref_normal{Eigen::Vector3d::UnitZ()};
  FitParameters fit;
  PreprocessParameters preprocess;
  MeshParameters mesh;
  Eigen::Vector3d axis_hint{Eigen::Vector3d::Zero()};
  Eigen::Vector3d origin_hint{Eigen::Vector3d::Zero()};
  bool has_origin_hint{false};
};

void usage(const char* program) {
  std::cout
      << "用法: " << program << " --input FILE --input-type pcd|mesh"
      << " --output-dir DIR [选项]\n\n"
      << "通用选项:\n"
      << "  --closed-side true|false       侧面拆分为两个带重叠的 patch\n"
      << "  --fit-mode pca|corners          NURBS 初始曲面方式\n"
      << "  --ref-normal X Y Z              拟合参考法向\n"
      << "  --interior-smoothness VALUE     内部平滑参数\n"
      << "  --interior-weight VALUE         内部数据权重\n"
      << "  --boundary-smoothness VALUE     边界平滑参数\n"
      << "  --boundary-weight VALUE         边界数据权重\n"
      << "  --uv-resolution INTEGER         UV 输出分辨率\n"
      << "  --mesh-resolution INTEGER       STL 输出分辨率\n"
      << "  --patch-overlap-degrees VALUE   双 patch 重叠角度\n"
      << "PCD 选项:\n"
      << "  --axis-hint X Y Z               已知轴向，短环带不宜用最大 PCA 轴\n"
      << "  --axis-origin X Y Z             已知轴线上参考点，使用输入 PCD 坐标\n"
      << "  --crop XMIN XMAX YMIN YMAX ZMIN ZMAX\n"
      << "  --voxel VALUE                   体素边长，0 表示不降采样\n"
      << "  --sor-mean-k INTEGER             统计滤波邻居数，0 表示关闭\n"
      << "  --sor-stddev VALUE\n"
      << "  --remove-plane true|false       自动剔除重力方向主平面\n"
      << "  --plane-distance VALUE          主平面 RANSAC 距离阈值\n"
      << "  --plane-min-ratio VALUE         主平面最小内点比例\n"
      << "  --plane-normal-cos VALUE        主平面法向与重力方向的余弦阈值\n"
      << "  --radius VALUE                  半径离群滤波搜索半径，0 表示关闭\n"
      << "  --radius-min-neighbors INTEGER  半径滤波最小邻居数\n"
      << "  --mls-radius VALUE               MLS 搜索半径，0 表示关闭\n"
      << "  --polynomial-order INTEGER\n"
      << "  --gp3-radius VALUE               GP3 搜索半径，0 表示关闭\n"
      << "  --gp3-mu VALUE --gp3-neighbors INTEGER\n"
      << "Mesh 选项:\n"
      << "  --mesh-scale VALUE               STL 单位缩放，默认 0.001\n"
      << "  --mesh-samples INTEGER\n"
      << "  --endcap-normal-threshold VALUE\n";
}

std::string value(int argc, char** argv, int& index) {
  if (index + 1 >= argc) {
    throw std::runtime_error(std::string("参数缺少值: ") + argv[index]);
  }
  return argv[++index];
}

bool boolean(const std::string& text) {
  if (text == "true" || text == "1" || text == "yes") return true;
  if (text == "false" || text == "0" || text == "no") return false;
  throw std::runtime_error("布尔参数必须是 true 或 false: " + text);
}

Options parse(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "--help" || argument == "-h") {
      usage(argv[0]);
      std::exit(0);
    } else if (argument == "--axis-hint") {
      for (int k = 0; k < 3; ++k) options.axis_hint[k] = std::stod(value(argc, argv, index));
      if (!options.axis_hint.allFinite() || options.axis_hint.norm() < 1e-9) throw std::runtime_error("axis-hint 必须是有限非零向量");
    } else if (argument == "--axis-origin") {
      for (int k = 0; k < 3; ++k) options.origin_hint[k] = std::stod(value(argc, argv, index));
      options.has_origin_hint = true;
      if (!options.origin_hint.allFinite()) throw std::runtime_error("axis-origin 必须有限");
    } else if (argument == "--input") {
      options.input = value(argc, argv, index);
    } else if (argument == "--input-type") {
      options.input_type = value(argc, argv, index);
    } else if (argument == "--output-dir") {
      options.output_dir = value(argc, argv, index);
    } else if (argument == "--closed-side") {
      options.closed_side = boolean(value(argc, argv, index));
    } else if (argument == "--fit-mode") {
      const std::string mode = value(argc, argv, index);
      if (mode == "corners") options.fit.use_corners = true;
      else if (mode == "pca") options.fit.use_corners = false;
      else throw std::runtime_error("--fit-mode 必须是 pca 或 corners");
    } else if (argument == "--ref-normal") {
      options.ref_normal.x() = std::stod(value(argc, argv, index));
      options.ref_normal.y() = std::stod(value(argc, argv, index));
      options.ref_normal.z() = std::stod(value(argc, argv, index));
    } else if (argument == "--interior-smoothness") {
      options.fit.interior_smoothness = std::stod(value(argc, argv, index));
    } else if (argument == "--interior-weight") {
      options.fit.interior_weight = std::stod(value(argc, argv, index));
    } else if (argument == "--boundary-smoothness") {
      options.fit.boundary_smoothness = std::stod(value(argc, argv, index));
    } else if (argument == "--boundary-weight") {
      options.fit.boundary_weight = std::stod(value(argc, argv, index));
    } else if (argument == "--uv-resolution") {
      options.fit.uv_resolution = std::stoi(value(argc, argv, index));
    } else if (argument == "--mesh-resolution") {
      options.fit.mesh_resolution = std::stoi(value(argc, argv, index));
    } else if (argument == "--patch-overlap-degrees") {
      options.mesh.patch_overlap_degrees = std::stod(value(argc, argv, index));
    } else if (argument == "--crop") {
      options.preprocess.crop_enabled = true;
      options.preprocess.crop_min.x() = std::stof(value(argc, argv, index));
      options.preprocess.crop_max.x() = std::stof(value(argc, argv, index));
      options.preprocess.crop_min.y() = std::stof(value(argc, argv, index));
      options.preprocess.crop_max.y() = std::stof(value(argc, argv, index));
      options.preprocess.crop_min.z() = std::stof(value(argc, argv, index));
      options.preprocess.crop_max.z() = std::stof(value(argc, argv, index));
    } else if (argument == "--voxel") {
      options.preprocess.voxel_leaf = std::stod(value(argc, argv, index));
    } else if (argument == "--sor-mean-k") {
      options.preprocess.sor_mean_k = std::stoi(value(argc, argv, index));
    } else if (argument == "--sor-stddev") {
      options.preprocess.sor_stddev = std::stod(value(argc, argv, index));
    } else if (argument == "--remove-plane") {
      options.preprocess.remove_dominant_plane = boolean(value(argc, argv, index));
    } else if (argument == "--plane-distance") {
      options.preprocess.plane_distance_threshold = std::stod(value(argc, argv, index));
    } else if (argument == "--plane-min-ratio") {
      options.preprocess.plane_min_inlier_ratio = std::stod(value(argc, argv, index));
    } else if (argument == "--plane-normal-cos") {
      options.preprocess.plane_normal_cosine = std::stod(value(argc, argv, index));
    } else if (argument == "--radius") {
      options.preprocess.radius_search = std::stod(value(argc, argv, index));
    } else if (argument == "--radius-min-neighbors") {
      options.preprocess.radius_min_neighbors = std::stoi(value(argc, argv, index));
    } else if (argument == "--mls-radius") {
      options.preprocess.mls_radius = std::stod(value(argc, argv, index));
    } else if (argument == "--polynomial-order") {
      options.preprocess.polynomial_order = std::stoi(value(argc, argv, index));
    } else if (argument == "--gp3-radius") {
      options.preprocess.gp3_radius = std::stod(value(argc, argv, index));
    } else if (argument == "--gp3-mu") {
      options.preprocess.gp3_mu = std::stod(value(argc, argv, index));
    } else if (argument == "--gp3-neighbors") {
      options.preprocess.gp3_neighbors = std::stoi(value(argc, argv, index));
    } else if (argument == "--mesh-scale") {
      options.mesh.scale = std::stod(value(argc, argv, index));
    } else if (argument == "--mesh-samples") {
      options.mesh.sample_count = static_cast<std::size_t>(
          std::stoull(value(argc, argv, index)));
    } else if (argument == "--endcap-normal-threshold") {
      options.mesh.endcap_normal_threshold = std::stod(value(argc, argv, index));
    } else {
      throw std::runtime_error("未知参数: " + argument);
    }
  }
  if (options.input.empty() || options.output_dir.empty()) {
    throw std::runtime_error("必须提供 --input 和 --output-dir");
  }
  if (options.input_type != "pcd" && options.input_type != "mesh") {
    throw std::runtime_error("--input-type 必须是 pcd 或 mesh");
  }
  if (options.fit.uv_resolution < 2 || options.fit.mesh_resolution < 2 ||
      options.ref_normal.norm() < 1.0e-9 || options.mesh.sample_count < 16) {
    throw std::runtime_error("分辨率、参考法向或采样点数无效");
  }
  options.ref_normal.normalize();
  return options;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse(argc, argv);
    const boost::filesystem::path output_dir(options.output_dir);
    boost::filesystem::create_directories(output_dir);

    surface_fitting_adapter::PreparedCloud prepared;
    if (options.input_type == "pcd") {
      prepared = surface_fitting_adapter::preprocessPcd(
          options.input, output_dir, options.preprocess);
    } else {
      prepared = surface_fitting_adapter::sampleMeshSide(
          options.input, output_dir, options.mesh);
    }

    if (options.axis_hint.norm() > 0 || options.has_origin_hint) {
      if (options.input_type != "pcd") throw std::runtime_error("axis-hint/axis-origin 当前仅适用于 PCD，mesh 保持原端面筛选规则");
      prepared.pca.axis_hint = options.axis_hint;
      prepared.pca.origin_hint = options.origin_hint;
      prepared.pca.has_origin_hint = options.has_origin_hint;
    }
    std::vector<PatchInput> patches;
    if (options.closed_side) {
      patches = surface_fitting_adapter::splitClosedSide(
          prepared, options.mesh.patch_overlap_degrees);
    } else {
      PatchInput patch;
      patch.id = "patch_0";
      patch.cloud = prepared.cloud;
      patch.reference_normal = options.ref_normal;
      patches.push_back(patch);
    }

    std::vector<surface_fitting_adapter::FitResult> results;
    results.reserve(patches.size());
    for (const auto& patch : patches) {
      results.push_back(surface_fitting_adapter::fitPatch(
          patch, output_dir / patch.id, options.fit));
    }
    if (results.size() > 1) {
      surface_fitting_adapter::writeCombinedSurface(
          results, output_dir / "combined_surface.stl");
    }
    surface_fitting_adapter::writeRunMetrics(
        options.input, options.input_type, prepared, options.fit, results,
        options.closed_side ? options.mesh.patch_overlap_degrees : 0.0,
        output_dir);
    std::cout << "曲面拟合完成: " << options.input << " -> "
              << output_dir.string() << "，patch 数量: " << results.size() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "曲面拟合失败: " << error.what() << '\n';
    usage(argv[0]);
    return 1;
  }
}
