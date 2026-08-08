#include "multi_mapcher/configuration.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>

namespace multi_mapcher {
namespace {

template <typename Value>
Value optionalValue(const YAML::Node& _node, const char* _key, const Value& _default_value) {
  return _node && _node[_key] ? _node[_key].as<Value>() : _default_value;
}

Eigen::Matrix4d parseMatrix(const YAML::Node& _node, const char* _key) {
  const YAML::Node values = _node[_key];
  if (!values || !values.IsSequence() || values.size() != 16) {
    throw std::runtime_error(std::string(_key) + " must contain 16 row-major values");
  }
  Eigen::Matrix4d matrix;
  for (std::size_t index = 0; index < 16; ++index) {
    matrix(static_cast<Eigen::Index>(index / 4), static_cast<Eigen::Index>(index % 4)) =
        values[index].as<double>();
  }
  return matrix;
}

std::filesystem::path requiredPath(const YAML::Node& _node, const char* _key) {
  if (!_node[_key]) {
    throw std::runtime_error(std::string("Missing required YAML key: ") + _key);
  }
  return _node[_key].as<std::string>();
}

void requirePositive(const char* _name, double _value) {
  if (!std::isfinite(_value) || _value <= 0.0) {
    throw std::invalid_argument(std::string(_name) + " must be finite and greater than zero");
  }
}

void requireNonNegative(const char* _name, double _value) {
  if (!std::isfinite(_value) || _value < 0.0) {
    throw std::invalid_argument(std::string(_name) + " must be finite and non-negative");
  }
}

void validateParameters(const PgoParameters& _parameters) {
  const RegistrationParameters& registration = _parameters.registration_;
  requirePositive("registration.voxel_size", registration.voxel_size_);
  requirePositive("registration.max_correspondence_distance",
                  registration.max_correspondence_distance_);
  if (registration.maximum_iterations_ <= 0) {
    throw std::invalid_argument("registration.maximum_iterations must be greater than zero");
  }
  requireNonNegative("registration.fitness_score_distance", registration.fitness_score_distance_);
  if (registration.refinement_method_ != "none" && registration.refinement_method_ != "icp" &&
      registration.refinement_method_ != "gicp") {
    throw std::invalid_argument("registration.refinement_method must be none, icp, or gicp");
  }
  if (registration.maximum_correspondences_ <= 0) {
    throw std::invalid_argument("registration.maximum_correspondences must be greater than zero");
  }
  requirePositive("registration.normal_radius_gain", registration.normal_radius_gain_);
  requirePositive("registration.fpfh_radius_gain", registration.fpfh_radius_gain_);
  requirePositive("registration.robin_noise_bound_gain", registration.robin_noise_bound_gain_);
  requirePositive("registration.solver_noise_bound_gain", registration.solver_noise_bound_gain_);

  const LoopClosureParameters& loop = _parameters.loop_closure_;
  requirePositive("loop_closure.search_radius", loop.search_radius_);
  requireNonNegative("loop_closure.minimum_time_separation", loop.minimum_time_separation_);
  requirePositive("loop_closure.pose_voxel_size", loop.pose_voxel_size_);
  requireNonNegative("loop_closure.intra_session_acceptance_score",
                     loop.intra_session_acceptance_score_);
  requireNonNegative("loop_closure.inter_session_acceptance_score",
                     loop.inter_session_acceptance_score_);
  if (loop.history_cloud_stride_ == 0) {
    throw std::invalid_argument("loop_closure.history_cloud_stride must be greater than zero");
  }
  if (loop.inter_session_history_stride_ == 0) {
    throw std::invalid_argument(
        "loop_closure.inter_session_history_stride must be greater than zero");
  }
  if (loop.inter_session_registration_method_ != "gicp" &&
      loop.inter_session_registration_method_ != "kiss_matcher") {
    throw std::invalid_argument(
        "loop_closure.inter_session_registration_method must be gicp or kiss_matcher");
  }

  if (_parameters.map_frame_stride_ == 0) {
    throw std::invalid_argument("map_frame_stride must be greater than zero");
  }
  requirePositive("map_voxel_size", _parameters.map_voxel_size_);
  requirePositive("single_session.submap_voxel_size",
                  _parameters.single_session_submap_voxel_size_);
  requirePositive("single_session.odometry_variance",
                  _parameters.single_session_odometry_variance_);
  requirePositive("multi_session.initial_alignment_voxel_size",
                  _parameters.initial_alignment_voxel_size_);
  requirePositive("multi_session.submap_voxel_size", _parameters.inter_session_submap_voxel_size_);
  requirePositive("multi_session.odometry_variance", _parameters.inter_session_odometry_variance_);
  requirePositive("multi_session.max_correspondence_distance",
                  _parameters.inter_session_max_correspondence_distance_);
  requireNonNegative("multi_session.fitness_score_distance",
                     _parameters.inter_session_fitness_score_distance_);
  requirePositive("multi_session.search_radius", _parameters.inter_session_search_radius_);
  if (_parameters.initial_alignment_method_ != "kiss_matcher" &&
      _parameters.initial_alignment_method_ != "synchronized_trajectory") {
    throw std::invalid_argument(
        "multi_session.initial_alignment_method must be kiss_matcher or "
        "synchronized_trajectory");
  }
  requirePositive("multi_session.trajectory_timestamp_tolerance",
                  _parameters.trajectory_timestamp_tolerance_);
}

}  // namespace

ScanFormat parseScanFormat(const std::string& _value) {
  if (_value == "pcd") {
    return ScanFormat::kPcd;
  }
  if (_value == "bin_xyz") {
    return ScanFormat::kBinXyz;
  }
  if (_value == "bin_xyzi") {
    return ScanFormat::kBinXyzi;
  }
  if (_value == "none") {
    return ScanFormat::kNone;
  }
  throw std::runtime_error("Unsupported scan format: " + _value);
}

PoseFormat parsePoseFormat(const std::string& _value) {
  if (_value == "tum") {
    return PoseFormat::kTum;
  }
  if (_value == "xyz_quaternion_wxyz") {
    return PoseFormat::kXyzQuaternionWxyz;
  }
  throw std::runtime_error("Unsupported pose format: " + _value);
}

DatasetConfig loadDatasetConfig(const std::filesystem::path& _path) {
  const YAML::Node root = YAML::LoadFile(_path.string());
  DatasetConfig config;
  config.mode_ = optionalValue<std::string>(root, "mode", "single_session");
  if (config.mode_ != "single_session" && config.mode_ != "multi_session") {
    throw std::invalid_argument("mode must be single_session or multi_session");
  }
  config.output_directory_ = requiredPath(root, "output_directory");

  const YAML::Node sessions = root["sessions"];
  if (!sessions || !sessions.IsSequence() || sessions.size() == 0) {
    throw std::runtime_error("The dataset YAML requires at least one session");
  }

  std::unordered_set<std::string> session_names;
  for (const YAML::Node& node : sessions) {
    SessionInput input;
    input.name_ = optionalValue<std::string>(node, "name", "");
    input.input_type_ = optionalValue<std::string>(node, "input_type", "legacy");
    if (input.input_type_ != "legacy" && input.input_type_ != "converted_dataset" &&
        input.input_type_ != "result") {
      throw std::invalid_argument("input_type must be legacy, converted_dataset, or result");
    }
    input.converted_dataset_path_ =
        optionalValue<std::string>(node, "converted_dataset_path", std::string());
    input.result_directory_ = optionalValue<std::string>(node, "result_directory", std::string());
    input.sensor_ = optionalValue<std::string>(node, "sensor", std::string());
    if (input.input_type_ == "result") {
      input.pose_path_ = optionalValue<std::string>(node, "pose_path", std::string());
      if (input.result_directory_.empty()) {
        throw std::runtime_error("result input requires result_directory");
      }
    } else {
      input.pose_path_ = requiredPath(node, "pose_path");
    }
    input.timestamp_path_ = optionalValue<std::string>(node, "timestamp_path", std::string());
    input.scan_directory_ = optionalValue<std::string>(node, "scan_directory", std::string());
    input.global_map_path_ = optionalValue<std::string>(node, "global_map_path", std::string());
    input.g2o_path_ = optionalValue<std::string>(node, "g2o_path", std::string());
    input.ground_truth_path_ = optionalValue<std::string>(node, "ground_truth_path", std::string());
    input.scan_format_ = parseScanFormat(optionalValue<std::string>(node, "scan_format", "pcd"));
    input.pose_format_ = parsePoseFormat(optionalValue<std::string>(node, "pose_format", "tum"));
    input.scan_extension_ = optionalValue<std::string>(node, "scan_extension", ".pcd");
    input.scan_index_width_ = optionalValue<int>(node, "scan_index_width", 6);
    input.frame_stride_ = optionalValue<std::size_t>(node, "frame_stride", 1);
    input.maximum_frames_ = optionalValue<std::size_t>(node, "maximum_frames", 0);
    input.pose_time_tolerance_ns_ =
        optionalValue<std::int64_t>(node, "pose_time_tolerance_ns", 100000000);
    input.load_g2o_loop_edges_ = optionalValue<bool>(node, "load_g2o_loop_edges", false);
    input.frame_id_ = optionalValue<std::string>(node, "frame_id", "map");
    if (input.name_.empty()) {
      throw std::runtime_error("Each session requires a non-empty name");
    }
    if (!session_names.insert(input.name_).second) {
      throw std::invalid_argument("Session names must be unique: " + input.name_);
    }
    if (input.frame_stride_ == 0) {
      throw std::invalid_argument("frame_stride must be greater than zero: " + input.name_);
    }
    if (input.pose_time_tolerance_ns_ < 0) {
      throw std::invalid_argument("pose_time_tolerance_ns must be non-negative: " + input.name_);
    }
    if (input.scan_index_width_ < 0) {
      throw std::invalid_argument("scan_index_width must be non-negative: " + input.name_);
    }
    config.sessions_.push_back(std::move(input));
  }

  if (config.mode_ == "multi_session" && config.sessions_.size() < 2) {
    throw std::invalid_argument("multi_session mode requires at least two sessions");
  }

  const YAML::Node isae = root["isae"];
  config.isae_.enabled_ = optionalValue<bool>(isae, "enabled", false);
  config.isae_.central_session_ =
      optionalValue<std::string>(isae, "central_session", std::string());
  config.isae_.query_session_ = optionalValue<std::string>(isae, "query_session", std::string());
  config.isae_.timestamp_tolerance_ = optionalValue<double>(isae, "timestamp_tolerance", 0.2);
  if (isae && isae["gt_world_transform_query_to_central"]) {
    config.isae_.gt_world_transform_ = parseMatrix(isae, "gt_world_transform_query_to_central");
    config.isae_.has_gt_world_transform_ = true;
  } else if (isae && isae["lidar_extrinsic_query_to_central"]) {
    config.isae_.gt_world_transform_ = parseMatrix(isae, "lidar_extrinsic_query_to_central");
    config.isae_.has_gt_world_transform_ = true;
  }
  if (config.isae_.enabled_ &&
      (config.isae_.central_session_.empty() || config.isae_.query_session_.empty())) {
    throw std::runtime_error("iSAE requires central_session and query_session");
  }
  if (config.isae_.enabled_) {
    requirePositive("isae.timestamp_tolerance", config.isae_.timestamp_tolerance_);
    if (config.isae_.central_session_ == config.isae_.query_session_) {
      throw std::invalid_argument("iSAE central_session and query_session must differ");
    }
    if (session_names.count(config.isae_.central_session_) == 0 ||
        session_names.count(config.isae_.query_session_) == 0) {
      throw std::invalid_argument("iSAE session names must exist in sessions");
    }
  }
  return config;
}

PgoParameters loadPgoParameters(const std::filesystem::path& _path) {
  const YAML::Node root = YAML::LoadFile(_path.string());
  PgoParameters parameters;

  const YAML::Node registration = root["registration"];
  parameters.registration_.voxel_size_ = optionalValue<double>(registration, "voxel_size", 0.3);
  parameters.registration_.max_correspondence_distance_ =
      optionalValue<double>(registration, "max_correspondence_distance", 2.0);
  parameters.registration_.maximum_iterations_ =
      optionalValue<int>(registration, "maximum_iterations", 64);
  parameters.registration_.fitness_score_distance_ =
      optionalValue<double>(registration, "fitness_score_distance", 4.0);
  parameters.registration_.refinement_method_ =
      optionalValue<std::string>(registration, "refinement_method", "gicp");
  parameters.registration_.use_quatro_ = optionalValue<bool>(registration, "use_quatro", true);
  parameters.registration_.maximum_correspondences_ =
      optionalValue<int>(registration, "maximum_correspondences", 5000);
  parameters.registration_.normal_radius_gain_ =
      optionalValue<double>(registration, "normal_radius_gain", 3.0);
  parameters.registration_.fpfh_radius_gain_ =
      optionalValue<double>(registration, "fpfh_radius_gain", 5.0);
  parameters.registration_.robin_noise_bound_gain_ =
      optionalValue<double>(registration, "robin_noise_bound_gain", 1.0);
  parameters.registration_.solver_noise_bound_gain_ =
      optionalValue<double>(registration, "solver_noise_bound_gain", 0.75);

  const YAML::Node loop = root["loop_closure"];
  parameters.loop_closure_.search_radius_ = optionalValue<double>(loop, "search_radius", 30.0);
  parameters.loop_closure_.minimum_time_separation_ =
      optionalValue<double>(loop, "minimum_time_separation", 60.0);
  parameters.loop_closure_.pose_voxel_size_ = optionalValue<double>(loop, "pose_voxel_size", 1.0);
  parameters.loop_closure_.intra_session_acceptance_score_ =
      optionalValue<double>(loop, "intra_session_acceptance_score", 0.5);
  parameters.loop_closure_.inter_session_acceptance_score_ =
      optionalValue<double>(loop, "inter_session_acceptance_score", 0.4);
  parameters.loop_closure_.history_cloud_size_ =
      optionalValue<std::size_t>(loop, "history_cloud_size", 25);
  parameters.loop_closure_.history_cloud_stride_ =
      optionalValue<std::size_t>(loop, "history_cloud_stride", 5);
  parameters.loop_closure_.inter_session_source_history_size_ =
      optionalValue<std::size_t>(loop, "inter_session_source_history_size", 0);
  parameters.loop_closure_.inter_session_history_size_ =
      optionalValue<std::size_t>(loop, "inter_session_history_size", 5);
  parameters.loop_closure_.inter_session_history_stride_ =
      optionalValue<std::size_t>(loop, "inter_session_history_stride", 1);
  parameters.loop_closure_.inter_session_registration_method_ =
      optionalValue<std::string>(loop, "inter_session_registration_method", "gicp");
  parameters.number_of_threads_ = optionalValue<std::size_t>(root, "number_of_threads", 0);
  parameters.map_frame_stride_ = optionalValue<std::size_t>(root, "map_frame_stride", 1);
  parameters.map_voxel_size_ = optionalValue<double>(root, "map_voxel_size", 0.3);
  const YAML::Node single_session = root["single_session"];
  parameters.single_session_submap_voxel_size_ =
      optionalValue<double>(single_session, "submap_voxel_size", 0.4);
  parameters.single_session_odometry_variance_ =
      optionalValue<double>(single_session, "odometry_variance", 1e-8);
  const YAML::Node multi_session = root["multi_session"];
  parameters.initial_alignment_voxel_size_ =
      optionalValue<double>(multi_session, "initial_alignment_voxel_size", 0.5);
  parameters.inter_session_submap_voxel_size_ =
      optionalValue<double>(multi_session, "submap_voxel_size", 0.3);
  parameters.inter_session_odometry_variance_ =
      optionalValue<double>(multi_session, "odometry_variance", 1e-6);
  parameters.inter_session_max_correspondence_distance_ =
      optionalValue<double>(multi_session, "max_correspondence_distance", 100.0);
  parameters.inter_session_fitness_score_distance_ =
      optionalValue<double>(multi_session, "fitness_score_distance", 0.0);
  parameters.inter_session_search_radius_ =
      optionalValue<double>(multi_session, "search_radius", 10.0);
  parameters.initial_alignment_method_ =
      optionalValue<std::string>(multi_session, "initial_alignment_method", "kiss_matcher");
  parameters.trajectory_timestamp_tolerance_ =
      optionalValue<double>(multi_session, "trajectory_timestamp_tolerance", 0.2);
  validateParameters(parameters);
  return parameters;
}

}  // namespace multi_mapcher
