#include "multi_mapcher/pgo_utils.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_map>

#include "multi_mapcher/session_io.h"

namespace multi_mapcher {
namespace {

struct VoxelKey {
  std::int64_t x_;
  std::int64_t y_;
  std::int64_t z_;

  bool operator==(const VoxelKey& _other) const {
    return x_ == _other.x_ && y_ == _other.y_ && z_ == _other.z_;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& _key) const {
    const std::size_t x_hash = std::hash<std::int64_t>{}(_key.x_);
    const std::size_t y_hash = std::hash<std::int64_t>{}(_key.y_);
    const std::size_t z_hash = std::hash<std::int64_t>{}(_key.z_);
    return x_hash ^ (y_hash + 0x9e3779b9U + (x_hash << 6U) + (x_hash >> 2U)) ^
           (z_hash + 0x9e3779b9U + (y_hash << 6U) + (y_hash >> 2U));
  }
};

struct VoxelAccumulator {
  Eigen::Vector3d sum_ = Eigen::Vector3d::Zero();
  std::size_t count_ = 0;
};

double positionDistance(const Frame& _first, const Frame& _second) {
  return (_first.pose_.transform_.block<3, 1>(0, 3) - _second.pose_.transform_.block<3, 1>(0, 3))
      .norm();
}

double horizontalPositionDistance(const Frame& _first, const Frame& _second) {
  return (_first.pose_.transform_.block<2, 1>(0, 3) - _second.pose_.transform_.block<2, 1>(0, 3))
      .norm();
}

bool frameTimestampLess(const Frame& _frame, double _timestamp) {
  return _frame.pose_.timestamp_ < _timestamp;
}

std::optional<Eigen::Vector3d> interpolateTranslation(const SessionData& _session,
                                                      double _timestamp,
                                                      double _timestamp_tolerance) {
  const auto upper = std::lower_bound(_session.frames_.begin(), _session.frames_.end(), _timestamp,
                                      frameTimestampLess);
  if (upper != _session.frames_.end() && std::abs(upper->pose_.timestamp_ - _timestamp) <= 1e-9) {
    return upper->pose_.transform_.block<3, 1>(0, 3);
  }
  if (upper == _session.frames_.begin() || upper == _session.frames_.end()) {
    return std::nullopt;
  }
  const Frame& next = *upper;
  const Frame& previous = *(upper - 1);
  const double nearest_difference =
      std::min(_timestamp - previous.pose_.timestamp_, next.pose_.timestamp_ - _timestamp);
  if (nearest_difference > _timestamp_tolerance ||
      next.pose_.timestamp_ <= previous.pose_.timestamp_) {
    return std::nullopt;
  }
  const double ratio = (_timestamp - previous.pose_.timestamp_) /
                       (next.pose_.timestamp_ - previous.pose_.timestamp_);
  return (1.0 - ratio) * previous.pose_.transform_.block<3, 1>(0, 3) +
         ratio * next.pose_.transform_.block<3, 1>(0, 3);
}

}  // namespace

PointCloudPtr PgoUtils::voxelize(const PointCloudPtr& _cloud, double _voxel_size) {
  if (_voxel_size <= 0.0) {
    return PointCloudPtr(new PointCloud(*_cloud));
  }

  std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash> voxels;
  voxels.reserve(_cloud->size());
  const double inverse_voxel_size = 1.0 / _voxel_size;
  for (const pcl::PointXYZ& point : *_cloud) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    const VoxelKey key{static_cast<std::int64_t>(std::floor(point.x * inverse_voxel_size)),
                       static_cast<std::int64_t>(std::floor(point.y * inverse_voxel_size)),
                       static_cast<std::int64_t>(std::floor(point.z * inverse_voxel_size))};
    VoxelAccumulator& accumulator = voxels[key];
    accumulator.sum_ += Eigen::Vector3d(point.x, point.y, point.z);
    ++accumulator.count_;
  }

  PointCloudPtr filtered(new PointCloud);
  filtered->reserve(voxels.size());
  for (const auto& entry : voxels) {
    const Eigen::Vector3d centroid = entry.second.sum_ / static_cast<double>(entry.second.count_);
    filtered->emplace_back(static_cast<float>(centroid.x()), static_cast<float>(centroid.y()),
                           static_cast<float>(centroid.z()));
  }
  filtered->width = static_cast<std::uint32_t>(filtered->size());
  filtered->height = 1;
  return filtered;
}

PointCloudPtr PgoUtils::buildMap(const SessionData& _session, double _voxel_size,
                                 std::size_t _frame_stride) {
  if (_session.frames_.empty() && _session.global_map_) {
    return _session.global_map_;
  }
  if (_voxel_size <= 0.0 || _frame_stride == 0) {
    throw std::invalid_argument("Map voxel size and frame stride must be greater than zero");
  }
  const SessionIo session_io;
  std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash> voxels;
  const double inverse_voxel_size = 1.0 / _voxel_size;
  for (std::size_t frame_index = 0; frame_index < _session.frames_.size();
       frame_index += _frame_stride) {
    const Frame& frame = _session.frames_[frame_index];
    if (frame.scan_path_.empty() && (!frame.scan_ || frame.scan_->empty())) {
      continue;
    }
    const PointCloudPtr scan = session_io.loadFrameScan(frame);
    PointCloud transformed;
    pcl::transformPointCloud(*scan, transformed, frame.pose_.transform_.cast<float>());
    for (const pcl::PointXYZ& point : transformed) {
      if (!pcl::isFinite(point)) {
        continue;
      }
      const VoxelKey key{static_cast<std::int64_t>(std::floor(point.x * inverse_voxel_size)),
                         static_cast<std::int64_t>(std::floor(point.y * inverse_voxel_size)),
                         static_cast<std::int64_t>(std::floor(point.z * inverse_voxel_size))};
      VoxelAccumulator& accumulator = voxels[key];
      accumulator.sum_ += Eigen::Vector3d(point.x, point.y, point.z);
      ++accumulator.count_;
    }
  }
  if (!voxels.empty()) {
    PointCloudPtr map(new PointCloud);
    map->reserve(voxels.size());
    for (const auto& entry : voxels) {
      const Eigen::Vector3d centroid = entry.second.sum_ / static_cast<double>(entry.second.count_);
      map->emplace_back(static_cast<float>(centroid.x()), static_cast<float>(centroid.y()),
                        static_cast<float>(centroid.z()));
    }
    map->width = static_cast<std::uint32_t>(map->size());
    map->height = 1;
    return map;
  }
  PointCloudPtr map(new PointCloud);
  if (_session.global_map_) {
    *map = *_session.global_map_;
  }
  return map;
}

SessionData PgoUtils::applyTransform(const SessionData& _session,
                                     const Eigen::Matrix4d& _transform) {
  SessionData transformed_session = _session;
  for (Frame& frame : transformed_session.frames_) {
    frame.pose_.transform_ = _transform * frame.pose_.transform_;
  }
  if (transformed_session.global_map_ && !transformed_session.global_map_->empty()) {
    PointCloudPtr transformed(new PointCloud);
    pcl::transformPointCloud(*transformed_session.global_map_, *transformed,
                             _transform.cast<float>());
    transformed_session.global_map_ = transformed;
  }
  return transformed_session;
}

Eigen::Matrix4d PgoUtils::synchronizedTrajectoryTransform(const SessionData& _source,
                                                          const SessionData& _target,
                                                          double _timestamp_tolerance) {
  std::vector<Eigen::Vector3d> source_points;
  std::vector<Eigen::Vector3d> target_points;
  source_points.reserve(_source.frames_.size());
  target_points.reserve(_source.frames_.size());
  for (const Frame& source_frame : _source.frames_) {
    const std::optional<Eigen::Vector3d> target_point =
        interpolateTranslation(_target, source_frame.pose_.timestamp_, _timestamp_tolerance);
    if (!target_point) {
      continue;
    }
    source_points.push_back(source_frame.pose_.transform_.block<3, 1>(0, 3));
    target_points.push_back(*target_point);
  }
  if (source_points.size() < 3) {
    throw std::runtime_error(
        "Synchronized trajectory alignment requires at least three timestamp matches");
  }
  Eigen::Matrix3Xd source_matrix(3, source_points.size());
  Eigen::Matrix3Xd target_matrix(3, target_points.size());
  for (std::size_t index = 0; index < source_points.size(); ++index) {
    source_matrix.col(static_cast<Eigen::Index>(index)) = source_points[index];
    target_matrix.col(static_cast<Eigen::Index>(index)) = target_points[index];
  }
  return Eigen::umeyama(source_matrix, target_matrix, false);
}

PointCloudPtr PgoUtils::buildHistorySubmap(const SessionData& _session, std::size_t _center_index,
                                           std::size_t _backward_extent,
                                           std::size_t _forward_extent, std::size_t _stride,
                                           double _voxel_size) {
  const SessionIo session_io;
  PointCloudPtr unfiltered_submap(new PointCloud);
  std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash> voxels;
  const bool stream_voxelize = _voxel_size > 0.0;
  const double inverse_voxel_size = stream_voxelize ? 1.0 / _voxel_size : 0.0;
  const std::size_t stride = std::max<std::size_t>(_stride, 1);
  const bool center_only = _backward_extent == 0 && _forward_extent == 0;
  const long long begin =
      static_cast<long long>(_center_index) - static_cast<long long>(_backward_extent);
  const long long end = static_cast<long long>(_center_index) +
                        static_cast<long long>(_forward_extent) + (center_only ? 1 : 0);
  for (long long signed_index = begin; signed_index < end;
       signed_index += static_cast<long long>(stride)) {
    if (signed_index < 0 || signed_index >= static_cast<long long>(_session.frames_.size())) {
      continue;
    }
    const std::size_t index = static_cast<std::size_t>(signed_index);
    const Frame& frame = _session.frames_[index];
    if (frame.scan_path_.empty() && (!frame.scan_ || frame.scan_->empty())) {
      continue;
    }
    PointCloud transformed;
    pcl::transformPointCloud(*session_io.loadFrameScan(frame), transformed,
                             frame.pose_.transform_.cast<float>());
    if (!stream_voxelize) {
      *unfiltered_submap += transformed;
      continue;
    }
    for (const pcl::PointXYZ& point : transformed) {
      if (!pcl::isFinite(point)) {
        continue;
      }
      const VoxelKey key{static_cast<std::int64_t>(std::floor(point.x * inverse_voxel_size)),
                         static_cast<std::int64_t>(std::floor(point.y * inverse_voxel_size)),
                         static_cast<std::int64_t>(std::floor(point.z * inverse_voxel_size))};
      VoxelAccumulator& accumulator = voxels[key];
      accumulator.sum_ += Eigen::Vector3d(point.x, point.y, point.z);
      ++accumulator.count_;
    }
  }
  if (!stream_voxelize) {
    if (unfiltered_submap->empty()) {
      throw std::runtime_error("History submap has no scans");
    }
    return unfiltered_submap;
  }
  if (voxels.empty()) {
    throw std::runtime_error("History submap has no scans");
  }
  PointCloudPtr submap(new PointCloud);
  submap->reserve(voxels.size());
  for (const auto& entry : voxels) {
    const Eigen::Vector3d centroid = entry.second.sum_ / static_cast<double>(entry.second.count_);
    submap->emplace_back(static_cast<float>(centroid.x()), static_cast<float>(centroid.y()),
                         static_cast<float>(centroid.z()));
  }
  submap->width = static_cast<std::uint32_t>(submap->size());
  submap->height = 1;
  return submap;
}

std::vector<std::pair<std::size_t, std::size_t>> PgoUtils::findIntraCandidates(
    const SessionData& _session, const LoopClosureParameters& _parameters) {
  std::vector<std::pair<std::size_t, std::size_t>> pairs;
  std::size_t last_selected_index = 0;
  for (std::size_t source_index = 1; source_index < _session.frames_.size(); ++source_index) {
    if (horizontalPositionDistance(_session.frames_[source_index],
                                   _session.frames_[last_selected_index]) <
        _parameters.pose_voxel_size_) {
      continue;
    }
    double minimum_distance = std::numeric_limits<double>::max();
    std::size_t closest_index = _session.frames_.size();
    for (std::size_t target_index = 0; target_index < source_index; ++target_index) {
      const double time_difference = _session.frames_[source_index].pose_.timestamp_ -
                                     _session.frames_[target_index].pose_.timestamp_;
      const double distance = horizontalPositionDistance(_session.frames_[source_index],
                                                         _session.frames_[target_index]);
      if (time_difference > _parameters.minimum_time_separation_ &&
          distance < _parameters.search_radius_ && distance < minimum_distance) {
        minimum_distance = distance;
        closest_index = target_index;
      }
    }
    if (closest_index < _session.frames_.size()) {
      pairs.emplace_back(source_index, closest_index);
      last_selected_index = source_index;
    }
  }
  return pairs;
}

std::vector<std::pair<std::size_t, std::size_t>> PgoUtils::findInterCandidates(
    const SessionData& _source, const SessionData& _target, double _pose_voxel_size,
    double _search_radius) {
  std::vector<std::pair<std::size_t, std::size_t>> pairs;
  std::size_t last_selected_index = 0;
  for (std::size_t source_index = 1; source_index < _source.frames_.size(); ++source_index) {
    if (positionDistance(_source.frames_[source_index], _source.frames_[last_selected_index]) <
        _pose_voxel_size) {
      continue;
    }
    double minimum_distance = std::numeric_limits<double>::max();
    std::size_t closest_index = _target.frames_.size();
    for (std::size_t target_index = 0; target_index < _target.frames_.size(); ++target_index) {
      const double distance =
          positionDistance(_source.frames_[source_index], _target.frames_[target_index]);
      if (distance < _search_radius && distance < minimum_distance) {
        minimum_distance = distance;
        closest_index = target_index;
      }
    }
    if (closest_index < _target.frames_.size()) {
      pairs.emplace_back(source_index, closest_index);
      last_selected_index = source_index;
    }
  }
  return pairs;
}

std::pair<gtsam::NonlinearFactorGraph, gtsam::Values> PgoUtils::addSessionGraph(
    const SessionData& _session, std::size_t _key_offset, double _odometry_variance,
    const gtsam::NonlinearFactorGraph& _graph, const gtsam::Values& _initial) {
  gtsam::NonlinearFactorGraph graph = _graph;
  gtsam::Values initial = _initial;
  for (std::size_t index = 0; index < _session.frames_.size(); ++index) {
    initial.insert(_key_offset + index, gtsam::Pose3(_session.frames_[index].pose_.transform_));
  }
  if (_session.graph_edges_.empty()) {
    for (std::size_t index = 1; index < _session.frames_.size(); ++index) {
      const gtsam::Pose3 previous(_session.frames_[index - 1].pose_.transform_);
      const gtsam::Pose3 current(_session.frames_[index].pose_.transform_);
      graph.add(gtsam::BetweenFactor<gtsam::Pose3>(_key_offset + index - 1, _key_offset + index,
                                                   previous.between(current),
                                                   odometryNoise(_odometry_variance)));
    }
  } else {
    for (const GraphEdge& edge : _session.graph_edges_) {
      graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
          _key_offset + edge.source_index_, _key_offset + edge.target_index_,
          gtsam::Pose3(edge.transform_),
          edge.loop_edge_ ? loopNoise() : odometryNoise(_odometry_variance)));
    }
  }
  return {graph, initial};
}

gtsam::Values PgoUtils::optimizeGraph(const gtsam::NonlinearFactorGraph& _graph,
                                      const gtsam::Values& _initial) {
  gtsam::ISAM2Params parameters;
  parameters.relinearizeThreshold = 0.01;
  parameters.relinearizeSkip = 1;
  gtsam::ISAM2 isam(parameters);
  isam.update(_graph, _initial);
  for (int update_index = 0; update_index < 6; ++update_index) {
    isam.update();
  }
  return isam.calculateEstimate();
}

gtsam::noiseModel::Diagonal::shared_ptr PgoUtils::priorNoise() {
  return gtsam::noiseModel::Diagonal::Variances(
      (gtsam::Vector(6) << 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12).finished());
}

gtsam::noiseModel::Diagonal::shared_ptr PgoUtils::odometryNoise(double _variance) {
  return gtsam::noiseModel::Diagonal::Variances(
      (gtsam::Vector(6) << _variance, _variance, _variance, _variance, _variance, _variance)
          .finished());
}

gtsam::noiseModel::Base::shared_ptr PgoUtils::loopNoise() {
  const auto base = gtsam::noiseModel::Diagonal::Variances(
      (gtsam::Vector(6) << 0.5, 0.5, 0.5, 0.5, 0.5, 0.5).finished());
  return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1.0),
                                           base);
}

gtsam::noiseModel::Diagonal::shared_ptr PgoUtils::anchorNoise() {
  return gtsam::noiseModel::Diagonal::Variances(
      (gtsam::Vector(6) << M_PI * M_PI, M_PI * M_PI, M_PI * M_PI, 1e9, 1e9, 1e9).finished());
}

}  // namespace multi_mapcher
