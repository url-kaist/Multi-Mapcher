#include "multi_mapcher/isae_evaluator.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <vector>

namespace multi_mapcher {
namespace {

struct AlignmentResult {
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
  std::size_t correspondence_count_ = 0;
};

double timestampSeconds(double _value) {
  constexpr double nanoseconds_threshold = 1e12;
  return std::abs(_value) >= nanoseconds_threshold ? _value * 1e-9 : _value;
}

std::vector<Pose> loadTumTrajectory(const std::filesystem::path& _path) {
  std::ifstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to open GT trajectory: " + _path.string());
  }
  std::vector<Pose> trajectory;
  Pose pose;
  double tx;
  double ty;
  double tz;
  double qx;
  double qy;
  double qz;
  double qw;
  while (stream >> pose.timestamp_ >> tx >> ty >> tz >> qx >> qy >> qz >> qw) {
    pose.timestamp_ = timestampSeconds(pose.timestamp_);
    Eigen::Quaterniond quaternion(qw, qx, qy, qz);
    quaternion.normalize();
    pose.transform_ = Eigen::Matrix4d::Identity();
    pose.transform_.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
    pose.transform_.block<3, 1>(0, 3) = Eigen::Vector3d(tx, ty, tz);
    trajectory.push_back(pose);
  }
  if (trajectory.size() < 3) {
    throw std::runtime_error("GT trajectory requires at least three poses: " + _path.string());
  }
  return trajectory;
}

bool interpolatePose(const std::vector<Pose>& _trajectory, double _timestamp, double _tolerance,
                     Pose& _interpolated) {
  const auto upper =
      std::lower_bound(_trajectory.begin(), _trajectory.end(), _timestamp,
                       [](const Pose& _pose, double _value) { return _pose.timestamp_ < _value; });
  if (upper != _trajectory.end() && std::abs(upper->timestamp_ - _timestamp) <= 1e-9) {
    _interpolated = *upper;
    return true;
  }
  if (upper == _trajectory.begin() || upper == _trajectory.end()) {
    return false;
  }
  const Pose& next = *upper;
  const Pose& previous = *(upper - 1);
  const double nearest_difference =
      std::min(_timestamp - previous.timestamp_, next.timestamp_ - _timestamp);
  if (nearest_difference > _tolerance || next.timestamp_ <= previous.timestamp_) {
    return false;
  }
  const double ratio = (_timestamp - previous.timestamp_) / (next.timestamp_ - previous.timestamp_);
  const Eigen::Quaterniond previous_quaternion(previous.transform_.block<3, 3>(0, 0));
  const Eigen::Quaterniond next_quaternion(next.transform_.block<3, 3>(0, 0));
  _interpolated.timestamp_ = _timestamp;
  _interpolated.transform_ = Eigen::Matrix4d::Identity();
  _interpolated.transform_.block<3, 3>(0, 0) =
      previous_quaternion.slerp(ratio, next_quaternion).normalized().toRotationMatrix();
  _interpolated.transform_.block<3, 1>(0, 3) =
      (1.0 - ratio) * previous.transform_.block<3, 1>(0, 3) +
      ratio * next.transform_.block<3, 1>(0, 3);
  return true;
}

AlignmentResult alignTrajectory(const SessionData& _estimated, const std::vector<Pose>& _gt,
                                double _tolerance) {
  std::vector<Eigen::Vector3d> estimated_points;
  std::vector<Eigen::Vector3d> gt_points;
  for (const Frame& frame : _estimated.frames_) {
    Pose gt_pose;
    if (!interpolatePose(_gt, frame.pose_.timestamp_, _tolerance, gt_pose)) {
      continue;
    }
    estimated_points.push_back(frame.pose_.transform_.block<3, 1>(0, 3));
    gt_points.push_back(gt_pose.transform_.block<3, 1>(0, 3));
  }
  if (estimated_points.size() < 3) {
    throw std::runtime_error("Kabsch-Umeyama alignment requires at least three correspondences");
  }
  Eigen::Matrix3Xd estimated_matrix(3, estimated_points.size());
  Eigen::Matrix3Xd gt_matrix(3, gt_points.size());
  for (std::size_t index = 0; index < estimated_points.size(); ++index) {
    estimated_matrix.col(static_cast<Eigen::Index>(index)) = estimated_points[index];
    gt_matrix.col(static_cast<Eigen::Index>(index)) = gt_points[index];
  }
  AlignmentResult result;
  result.transform_ = Eigen::umeyama(estimated_matrix, gt_matrix, false);
  result.correspondence_count_ = estimated_points.size();
  return result;
}

const SessionInput& findInput(const DatasetConfig& _dataset, const std::string& _name) {
  const auto input =
      std::find_if(_dataset.sessions_.begin(), _dataset.sessions_.end(),
                   [&_name](const SessionInput& _candidate) { return _candidate.name_ == _name; });
  if (input == _dataset.sessions_.end()) {
    throw std::runtime_error("iSAE session is absent from dataset YAML: " + _name);
  }
  if (input->ground_truth_path_.empty()) {
    throw std::runtime_error("iSAE session requires ground_truth_path: " + _name);
  }
  return *input;
}

const SessionData& findSession(const std::vector<SessionData>& _sessions,
                               const std::string& _name) {
  const auto session =
      std::find_if(_sessions.begin(), _sessions.end(),
                   [&_name](const SessionData& _candidate) { return _candidate.name_ == _name; });
  if (session == _sessions.end()) {
    throw std::runtime_error("iSAE result is missing session: " + _name);
  }
  return *session;
}

IsaeStageResult evaluateStage(const SessionData& _central, const SessionData& _query,
                              const std::vector<Pose>& _central_gt,
                              const std::vector<Pose>& _query_gt,
                              const Eigen::Matrix4d& _gt_world_transform, double _tolerance) {
  const AlignmentResult central_alignment = alignTrajectory(_central, _central_gt, _tolerance);
  const AlignmentResult query_alignment = alignTrajectory(_query, _query_gt, _tolerance);
  IsaeStageResult result;
  result.error_transform_ =
      central_alignment.transform_.inverse() * _gt_world_transform * query_alignment.transform_;
  result.translation_error_m_ = result.error_transform_.block<3, 1>(0, 3).norm();
  const double cosine =
      std::clamp((result.error_transform_.block<3, 3>(0, 0).trace() - 1.0) * 0.5, -1.0, 1.0);
  result.rotation_error_deg_ = std::acos(cosine) * 180.0 / M_PI;
  result.central_correspondence_count_ = central_alignment.correspondence_count_;
  result.query_correspondence_count_ = query_alignment.correspondence_count_;
  return result;
}

void writeMatrix(std::ofstream& _stream, const std::string& _name, const Eigen::Matrix4d& _matrix) {
  _stream << _name;
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      _stream << ' ' << _matrix(row, column);
    }
  }
  _stream << '\n';
}

}  // namespace

IsaeResult IsaeEvaluator::evaluate(const MultiSessionResult& _result,
                                   const DatasetConfig& _dataset) const {
  if (!_dataset.isae_.enabled_) {
    throw std::invalid_argument("iSAE is disabled in dataset YAML");
  }
  const SessionInput& central_input = findInput(_dataset, _dataset.isae_.central_session_);
  const SessionInput& query_input = findInput(_dataset, _dataset.isae_.query_session_);
  const std::vector<Pose> central_gt = loadTumTrajectory(central_input.ground_truth_path_);
  const std::vector<Pose> query_gt = loadTumTrajectory(query_input.ground_truth_path_);

  IsaeResult result;
  result.central_session_ = central_input.name_;
  result.query_session_ = query_input.name_;
  if (_dataset.isae_.has_gt_world_transform_) {
    result.gt_world_transform_ = _dataset.isae_.gt_world_transform_;
    result.gt_world_transform_source_ = "yaml";
  } else {
    result.gt_world_transform_ = Eigen::Matrix4d::Identity();
    result.gt_world_transform_source_ = "shared_gt_world_identity";
  }
  result.before_ =
      evaluateStage(findSession(_result.before_, result.central_session_),
                    findSession(_result.before_, result.query_session_), central_gt, query_gt,
                    result.gt_world_transform_, _dataset.isae_.timestamp_tolerance_);
  result.after_ =
      evaluateStage(findSession(_result.after_, result.central_session_),
                    findSession(_result.after_, result.query_session_), central_gt, query_gt,
                    result.gt_world_transform_, _dataset.isae_.timestamp_tolerance_);
  return result;
}

void IsaeEvaluator::save(const IsaeResult& _result, const std::filesystem::path& _path) const {
  std::ofstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to write iSAE result: " + _path.string());
  }
  stream << std::fixed << std::setprecision(9) << "metric iSAE\n"
         << "central_session " << _result.central_session_ << '\n'
         << "query_session " << _result.query_session_ << '\n'
         << "gt_world_transform_direction query_to_central\n"
         << "gt_world_transform_source " << _result.gt_world_transform_source_ << '\n';
  writeMatrix(stream, "gt_world_transform", _result.gt_world_transform_);
  stream << "before_translation_error_m " << _result.before_.translation_error_m_ << '\n'
         << "before_rotation_error_deg " << _result.before_.rotation_error_deg_ << '\n'
         << "before_central_correspondence_count " << _result.before_.central_correspondence_count_
         << '\n'
         << "before_query_correspondence_count " << _result.before_.query_correspondence_count_
         << '\n';
  writeMatrix(stream, "before_error_transform", _result.before_.error_transform_);
  stream << "after_translation_error_m " << _result.after_.translation_error_m_ << '\n'
         << "after_rotation_error_deg " << _result.after_.rotation_error_deg_ << '\n'
         << "after_central_correspondence_count " << _result.after_.central_correspondence_count_
         << '\n'
         << "after_query_correspondence_count " << _result.after_.query_correspondence_count_
         << '\n';
  writeMatrix(stream, "after_error_transform", _result.after_.error_transform_);
}

}  // namespace multi_mapcher
