#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <stdexcept>

#include "multi_mapcher/pgo.h"
#include "multi_mapcher/pgo_utils.h"
#include "multi_mapcher/registration.h"

namespace multi_mapcher {

SingleSessionResult SingleSessionPgo::run(const SessionData& _session,
                                          const PgoParameters& _parameters) const {
  if (_session.frames_.empty()) {
    throw std::invalid_argument("Single-session PGO requires poses");
  }

  SingleSessionResult result;
  result.before_ = _session;
  result.after_ = _session;
  result.before_.global_map_ = PgoUtils::buildMap(result.before_, _parameters.map_voxel_size_,
                                                  _parameters.map_frame_stride_);
  if (result.after_.graph_edges_.empty()) {
    for (std::size_t index = 1; index < _session.frames_.size(); ++index) {
      GraphEdge edge;
      edge.source_index_ = index - 1;
      edge.target_index_ = index;
      edge.transform_ = _session.frames_[index - 1].pose_.transform_.inverse() *
                        _session.frames_[index].pose_.transform_;
      result.after_.graph_edges_.push_back(edge);
    }
  }

  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;
  const auto graph_state = PgoUtils::addSessionGraph(
      _session, 0, _parameters.single_session_odometry_variance_, graph, initial);
  graph = graph_state.first;
  initial = graph_state.second;
  graph.add(gtsam::PriorFactor<gtsam::Pose3>(
      0, gtsam::Pose3(_session.frames_.front().pose_.transform_), PgoUtils::priorNoise()));

  const Registration registration;
  RegistrationParameters registration_parameters = _parameters.registration_;
  registration_parameters.voxel_size_ = _parameters.single_session_submap_voxel_size_;
  const std::size_t source_extent = (_parameters.loop_closure_.history_cloud_size_ / 5) *
                                    _parameters.loop_closure_.history_cloud_stride_;
  const std::size_t target_extent = _parameters.loop_closure_.history_cloud_size_ *
                                    _parameters.loop_closure_.history_cloud_stride_;
  const auto candidates = PgoUtils::findIntraCandidates(_session, _parameters.loop_closure_);
  for (const auto& candidate : candidates) {
    const std::size_t source_index = candidate.first;
    const std::size_t target_index = candidate.second;
    const PointCloudPtr source_submap =
        PgoUtils::buildHistorySubmap(_session, source_index, source_extent, source_extent,
                                     _parameters.loop_closure_.history_cloud_stride_,
                                     _parameters.single_session_submap_voxel_size_);
    const PointCloudPtr target_submap =
        PgoUtils::buildHistorySubmap(_session, target_index, target_extent, target_extent,
                                     _parameters.loop_closure_.history_cloud_stride_,
                                     _parameters.single_session_submap_voxel_size_);
    const RegistrationResult registration_result =
        registration.align(source_submap, target_submap, registration_parameters);

    LoopClosure loop;
    loop.source_index_ = source_index;
    loop.target_index_ = target_index;
    loop.score_ = registration_result.score_;
    loop.accepted_ =
        registration_result.converged_ && registration_result.score_valid_ &&
        registration_result.score_ <= _parameters.loop_closure_.intra_session_acceptance_score_;
    const Eigen::Matrix4d corrected_source =
        registration_result.transform_ * _session.frames_[source_index].pose_.transform_;
    loop.transform_ = corrected_source.inverse() * _session.frames_[target_index].pose_.transform_;
    result.after_.loop_closures_.push_back(loop);
    if (loop.accepted_) {
      graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
          source_index, target_index, gtsam::Pose3(loop.transform_), PgoUtils::loopNoise()));
      GraphEdge edge;
      edge.source_index_ = source_index;
      edge.target_index_ = target_index;
      edge.transform_ = loop.transform_;
      edge.loop_edge_ = true;
      result.after_.graph_edges_.push_back(edge);
    }
  }

  const gtsam::Values optimized = PgoUtils::optimizeGraph(graph, initial);
  for (std::size_t index = 0; index < result.after_.frames_.size(); ++index) {
    result.after_.frames_[index].pose_.transform_ = optimized.at<gtsam::Pose3>(index).matrix();
  }
  result.after_.global_map_ =
      PgoUtils::buildMap(result.after_, _parameters.map_voxel_size_, _parameters.map_frame_stride_);
  return result;
}

}  // namespace multi_mapcher
