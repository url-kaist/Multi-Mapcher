#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <atomic>
#include <boost/make_shared.hpp>
#include <exception>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "multi_mapcher/anchored_between_factor.h"
#include "multi_mapcher/pgo.h"
#include "multi_mapcher/pgo_utils.h"
#include "multi_mapcher/registration.h"

namespace multi_mapcher {
namespace {

PointCloudPtr mergeMaps(const std::vector<SessionData>& _sessions, double _voxel_size) {
  PointCloudPtr merged(new PointCloud);
  for (const SessionData& session : _sessions) {
    if (session.global_map_) {
      *merged += *session.global_map_;
    }
  }
  return PgoUtils::voxelize(merged, _voxel_size);
}

bool hasIntraSessionLoop(const SessionData& _session) {
  return std::any_of(_session.graph_edges_.begin(), _session.graph_edges_.end(),
                     [](const GraphEdge& _edge) { return _edge.loop_edge_; });
}

std::pair<RegistrationResult, std::string> initialAlignment(const SessionData& _source,
                                                            const SessionData& _target,
                                                            const PgoParameters& _parameters) {
  if (_parameters.initial_alignment_method_ == "synchronized_trajectory") {
    RegistrationResult alignment;
    alignment.transform_ = PgoUtils::synchronizedTrajectoryTransform(
        _source, _target, _parameters.trajectory_timestamp_tolerance_);
    alignment.converged_ = true;
    return {alignment, "synchronized_trajectory"};
  }
  if (_parameters.initial_alignment_method_ != "kiss_matcher") {
    throw std::invalid_argument(
        "initial_alignment_method must be kiss_matcher or synchronized_trajectory");
  }
  const Registration registration;
  RegistrationParameters registration_parameters = _parameters.registration_;
  registration_parameters.voxel_size_ = _parameters.initial_alignment_voxel_size_;
  RegistrationResult alignment =
      registration.align(_source.global_map_, _target.global_map_, registration_parameters);
  std::string method = "kiss_matcher_" + _parameters.registration_.refinement_method_;
  if (!alignment.converged_) {
    throw std::runtime_error("KISS-Matcher initial alignment failed for " + _source.name_ + " -> " +
                             _target.name_);
  }
  return {alignment, method};
}

InterSessionLoop registerInterCandidate(const SessionData& _source, const SessionData& _target,
                                        const std::pair<std::size_t, std::size_t>& _candidate,
                                        const RegistrationParameters& _registration_parameters,
                                        std::size_t _source_history, std::size_t _target_history,
                                        std::size_t _history_stride, double _submap_voxel_size,
                                        double _acceptance_score,
                                        const std::string& _registration_method) {
  const std::size_t source_index = _candidate.first;
  const std::size_t target_index = _candidate.second;
  const PointCloudPtr source_cloud = PgoUtils::buildHistorySubmap(
      _source, source_index, _source_history, _source_history, _history_stride, _submap_voxel_size);
  const PointCloudPtr target_cloud = PgoUtils::buildHistorySubmap(
      _target, target_index, _target_history, _target_history, _history_stride, _submap_voxel_size);
  const Registration registration;
  RegistrationResult registration_result;
  if (_registration_method == "kiss_matcher") {
    registration_result =
        registration.align(source_cloud, target_cloud, _registration_parameters, true);
  } else if (_registration_method == "gicp") {
    RegistrationParameters refinement_parameters = _registration_parameters;
    refinement_parameters.voxel_size_ = 0.0;
    registration_result = registration.alignFromInitial(
        source_cloud, target_cloud, Eigen::Matrix4d::Identity(), refinement_parameters);
  } else {
    throw std::invalid_argument("inter-session registration method must be gicp or kiss_matcher");
  }

  InterSessionLoop loop;
  loop.source_session_ = _source.name_;
  loop.target_session_ = _target.name_;
  loop.source_index_ = source_index;
  loop.target_index_ = target_index;
  loop.score_ = registration_result.score_;
  loop.accepted_ = registration_result.converged_ && registration_result.score_valid_ &&
                   registration_result.score_ <= _acceptance_score;
  const Eigen::Matrix4d corrected_source =
      registration_result.transform_ * _source.frames_[source_index].pose_.transform_;
  loop.transform_ = corrected_source.inverse() * _target.frames_[target_index].pose_.transform_;
  return loop;
}

void runInterRegistrationWorker(const SessionData& _source, const SessionData& _target,
                                const std::vector<std::pair<std::size_t, std::size_t>>& _candidates,
                                const RegistrationParameters& _registration_parameters,
                                std::size_t _source_history, std::size_t _target_history,
                                std::size_t _history_stride, double _submap_voxel_size,
                                double _acceptance_score, const std::string& _registration_method,
                                std::atomic<std::size_t>& _next_index,
                                std::vector<InterSessionLoop>& _loops,
                                std::exception_ptr& _exception, std::mutex& _exception_mutex) {
  while (true) {
    const std::size_t index = _next_index.fetch_add(1);
    if (index >= _candidates.size()) {
      return;
    }
    try {
      _loops[index] =
          registerInterCandidate(_source, _target, _candidates[index], _registration_parameters,
                                 _source_history, _target_history, _history_stride,
                                 _submap_voxel_size, _acceptance_score, _registration_method);
    } catch (...) {
      std::lock_guard<std::mutex> lock(_exception_mutex);
      if (!_exception) {
        _exception = std::current_exception();
      }
      return;
    }
  }
}

std::vector<InterSessionLoop> registerInterCandidates(
    const SessionData& _source, const SessionData& _target,
    const std::vector<std::pair<std::size_t, std::size_t>>& _candidates,
    const RegistrationParameters& _registration_parameters, const PgoParameters& _parameters) {
  std::vector<InterSessionLoop> loops(_candidates.size());
  if (_candidates.empty()) {
    return loops;
  }
  const std::size_t available_threads = _parameters.number_of_threads_ == 0
                                            ? std::thread::hardware_concurrency()
                                            : _parameters.number_of_threads_;
  const std::size_t thread_count =
      std::min(_candidates.size(), std::max<std::size_t>(1, available_threads));
  std::atomic<std::size_t> next_index(0);
  std::exception_ptr exception;
  std::mutex exception_mutex;
  std::vector<std::thread> workers;
  workers.reserve(thread_count);
  for (std::size_t index = 0; index < thread_count; ++index) {
    workers.emplace_back(runInterRegistrationWorker, std::cref(_source), std::cref(_target),
                         std::cref(_candidates), std::cref(_registration_parameters),
                         _parameters.loop_closure_.inter_session_source_history_size_,
                         _parameters.loop_closure_.inter_session_history_size_,
                         _parameters.loop_closure_.inter_session_history_stride_,
                         _parameters.inter_session_submap_voxel_size_,
                         _parameters.loop_closure_.inter_session_acceptance_score_,
                         std::cref(_parameters.loop_closure_.inter_session_registration_method_),
                         std::ref(next_index), std::ref(loops), std::ref(exception),
                         std::ref(exception_mutex));
  }
  for (std::thread& worker : workers) {
    worker.join();
  }
  if (exception) {
    std::rethrow_exception(exception);
  }
  return loops;
}

}  // namespace

MultiSessionResult MultiSessionPgo::run(const std::vector<SessionData>& _sessions,
                                        const PgoParameters& _parameters) const {
  if (_sessions.size() < 2) {
    throw std::invalid_argument("Multi-session PGO requires at least two sessions");
  }
  for (const SessionData& session : _sessions) {
    if (session.frames_.empty()) {
      throw std::invalid_argument("Multi-session PGO requires poses for session: " + session.name_);
    }
    if (!hasIntraSessionLoop(session)) {
      throw std::invalid_argument(
          "Multi-session PGO requires at least one intra-session loop constraint for session: " +
          session.name_ +
          ". Use a verified single-session after/ result or a G2O graph with loop edges");
    }
  }

  MultiSessionResult result;
  result.before_ = _sessions;
  result.after_ = _sessions;
  for (SessionData& session : result.before_) {
    if (!session.global_map_ || session.global_map_->empty()) {
      session.global_map_ =
          PgoUtils::buildMap(session, _parameters.map_voxel_size_, _parameters.map_frame_stride_);
    }
  }

  std::vector<Eigen::Matrix4d> anchors(_sessions.size(), Eigen::Matrix4d::Identity());
  std::vector<SessionData> aligned_sessions = result.before_;
  for (std::size_t session_index = 1; session_index < _sessions.size(); ++session_index) {
    const auto alignment_state =
        initialAlignment(result.before_[session_index], result.before_.front(), _parameters);
    const RegistrationResult& alignment = alignment_state.first;
    const std::string& method = alignment_state.second;
    anchors[session_index] = alignment.transform_;
    aligned_sessions[session_index] =
        PgoUtils::applyTransform(result.before_[session_index], alignment.transform_);

    SessionAlignment saved_alignment;
    saved_alignment.source_session_ = _sessions[session_index].name_;
    saved_alignment.target_session_ = _sessions.front().name_;
    saved_alignment.method_ = method;
    saved_alignment.transform_ = alignment.transform_;
    saved_alignment.score_ = alignment.score_;
    saved_alignment.score_valid_ = alignment.score_valid_;
    saved_alignment.converged_ = alignment.converged_;
    result.alignments_.push_back(saved_alignment);
  }

  std::vector<std::size_t> key_offsets(_sessions.size(), 0);
  std::size_t total_frame_count = 0;
  for (std::size_t index = 0; index < _sessions.size(); ++index) {
    key_offsets[index] = total_frame_count;
    total_frame_count += _sessions[index].frames_.size();
  }
  const std::size_t anchor_offset = total_frame_count;

  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;
  for (std::size_t session_index = 0; session_index < _sessions.size(); ++session_index) {
    const auto graph_state =
        PgoUtils::addSessionGraph(_sessions[session_index], key_offsets[session_index],
                                  _parameters.inter_session_odometry_variance_, graph, initial);
    graph = graph_state.first;
    initial = graph_state.second;
    graph.add(gtsam::PriorFactor<gtsam::Pose3>(
        key_offsets[session_index],
        gtsam::Pose3(_sessions[session_index].frames_.front().pose_.transform_),
        PgoUtils::priorNoise()));
    initial.insert(anchor_offset + session_index, gtsam::Pose3(anchors[session_index]));
    graph.add(gtsam::PriorFactor<gtsam::Pose3>(
        anchor_offset + session_index, gtsam::Pose3(anchors[session_index]),
        session_index == 0 ? PgoUtils::priorNoise() : PgoUtils::anchorNoise()));
  }

  RegistrationParameters inter_registration_parameters = _parameters.registration_;
  inter_registration_parameters.voxel_size_ = _parameters.inter_session_submap_voxel_size_;
  inter_registration_parameters.max_correspondence_distance_ =
      _parameters.inter_session_max_correspondence_distance_;
  inter_registration_parameters.fitness_score_distance_ =
      _parameters.inter_session_fitness_score_distance_;
  for (std::size_t source_session_index = 1; source_session_index < _sessions.size();
       ++source_session_index) {
    const auto candidates = PgoUtils::findInterCandidates(
        aligned_sessions[source_session_index], aligned_sessions.front(),
        _parameters.loop_closure_.pose_voxel_size_, _parameters.inter_session_search_radius_);
    const std::vector<InterSessionLoop> loops =
        registerInterCandidates(aligned_sessions[source_session_index], aligned_sessions.front(),
                                candidates, inter_registration_parameters, _parameters);
    for (const InterSessionLoop& loop : loops) {
      result.inter_session_loops_.push_back(loop);
      if (loop.accepted_) {
        graph.add(boost::make_shared<AnchoredBetweenFactor<gtsam::Pose3>>(
            key_offsets[source_session_index] + loop.source_index_,
            key_offsets.front() + loop.target_index_, anchor_offset + source_session_index,
            anchor_offset, gtsam::Pose3(loop.transform_), PgoUtils::loopNoise()));
      }
    }
  }

  const gtsam::Values optimized = PgoUtils::optimizeGraph(graph, initial);
  for (std::size_t session_index = 0; session_index < _sessions.size(); ++session_index) {
    const Eigen::Matrix4d anchor =
        optimized.at<gtsam::Pose3>(anchor_offset + session_index).matrix();
    if (session_index > 0) {
      result.alignments_[session_index - 1].transform_ = anchor;
    }
    for (std::size_t frame_index = 0; frame_index < result.after_[session_index].frames_.size();
         ++frame_index) {
      result.after_[session_index].frames_[frame_index].pose_.transform_ =
          anchor * optimized.at<gtsam::Pose3>(key_offsets[session_index] + frame_index).matrix();
    }
    result.after_[session_index].global_map_ = PgoUtils::buildMap(
        result.after_[session_index], _parameters.map_voxel_size_, _parameters.map_frame_stride_);
  }
  result.merged_map_ = mergeMaps(result.after_, _parameters.map_voxel_size_);
  return result;
}

}  // namespace multi_mapcher
