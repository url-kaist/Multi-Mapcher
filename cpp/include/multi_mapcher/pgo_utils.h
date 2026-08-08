#pragma once

#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <cstddef>
#include <utility>
#include <vector>

#include "multi_mapcher/data_types.h"

namespace multi_mapcher {

class PgoUtils {
 public:
  /**
   * @brief Downsamples a cloud without a bounded dense voxel index.
   * @param _cloud Input point cloud.
   * @param _voxel_size Voxel leaf size.
   * @return Centroid point cloud.
   */
  static PointCloudPtr voxelize(const PointCloudPtr& _cloud, double _voxel_size);

  /**
   * @brief Builds a voxelized map from lazy frame scans.
   * @param _session Input session.
   * @param _voxel_size Map voxel size.
   * @param _frame_stride Scan sampling stride for map output.
   * @return Built map.
   */
  static PointCloudPtr buildMap(const SessionData& _session, double _voxel_size,
                                std::size_t _frame_stride = 1);

  /**
   * @brief Applies a rigid transform to session poses and map.
   * @param _session Input session.
   * @param _transform Global transform.
   * @return Transformed session.
   */
  static SessionData applyTransform(const SessionData& _session, const Eigen::Matrix4d& _transform);

  /**
   * @brief Aligns synchronized trajectory translations without using GT.
   * @param _source Source session.
   * @param _target Target session.
   * @param _timestamp_tolerance Maximum timestamp association difference.
   * @return Rigid source-to-target world-frame transform.
   */
  static Eigen::Matrix4d synchronizedTrajectoryTransform(const SessionData& _source,
                                                         const SessionData& _target,
                                                         double _timestamp_tolerance);

  /**
   * @brief Builds a world-frame history submap around a frame.
   * @param _session Input session.
   * @param _center_index Center frame index.
   * @param _backward_extent Backward index extent.
   * @param _forward_extent Forward index extent.
   * @param _stride Frame stride.
   * @param _voxel_size Submap voxel size.
   * @return Voxelized history submap.
   */
  static PointCloudPtr buildHistorySubmap(const SessionData& _session, std::size_t _center_index,
                                          std::size_t _backward_extent, std::size_t _forward_extent,
                                          std::size_t _stride, double _voxel_size);

  /**
   * @brief Finds pose-voxelized intra-session loop candidates.
   * @param _session Input session.
   * @param _parameters Loop candidate parameters.
   * @return Source and target frame pairs.
   */
  static std::vector<std::pair<std::size_t, std::size_t>> findIntraCandidates(
      const SessionData& _session, const LoopClosureParameters& _parameters);

  /**
   * @brief Finds pose-voxelized inter-session loop candidates.
   * @param _source Aligned source session.
   * @param _target Target session.
   * @param _pose_voxel_size Source pose sampling distance.
   * @param _search_radius Inter-session search radius.
   * @return Source and target frame pairs.
   */
  static std::vector<std::pair<std::size_t, std::size_t>> findInterCandidates(
      const SessionData& _source, const SessionData& _target, double _pose_voxel_size,
      double _search_radius);

  /**
   * @brief Adds reference-compatible odometry and optional G2O edges.
   * @param _session Input session.
   * @param _key_offset Graph key offset.
   * @param _odometry_variance Odometry factor variance.
   * @param _graph Existing graph.
   * @param _initial Existing initial values.
   * @return Updated graph and initial values.
   */
  static std::pair<gtsam::NonlinearFactorGraph, gtsam::Values> addSessionGraph(
      const SessionData& _session, std::size_t _key_offset, double _odometry_variance,
      const gtsam::NonlinearFactorGraph& _graph, const gtsam::Values& _initial);

  /**
   * @brief Optimizes a graph with the reference iSAM2 update schedule.
   * @param _graph Factor graph.
   * @param _initial Initial values.
   * @return Optimized values.
   */
  static gtsam::Values optimizeGraph(const gtsam::NonlinearFactorGraph& _graph,
                                     const gtsam::Values& _initial);

  /**
   * @brief Returns reference-compatible prior noise.
   * @return Prior noise model.
   */
  static gtsam::noiseModel::Diagonal::shared_ptr priorNoise();

  /**
   * @brief Returns reference-compatible odometry noise.
   * @param _variance Factor variance.
   * @return Odometry noise model.
   */
  static gtsam::noiseModel::Diagonal::shared_ptr odometryNoise(double _variance);

  /**
   * @brief Returns reference-compatible robust loop noise.
   * @return Robust loop noise model.
   */
  static gtsam::noiseModel::Base::shared_ptr loopNoise();

  /**
   * @brief Returns a weak session-anchor prior.
   * @return Weak prior noise model.
   */
  static gtsam::noiseModel::Diagonal::shared_ptr anchorNoise();
};

}  // namespace multi_mapcher
