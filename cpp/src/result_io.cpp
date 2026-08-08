#include "multi_mapcher/result_io.h"

#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "multi_mapcher/session_io.h"

namespace multi_mapcher {
namespace {

std::string edgeLine(std::size_t _source, std::size_t _target, const Eigen::Matrix4d& _transform) {
  std::ostringstream stream;
  const Eigen::Quaterniond quaternion(_transform.block<3, 3>(0, 0));
  stream << "EDGE_SE3:QUAT " << _source << ' ' << _target << ' ' << _transform(0, 3) << ' '
         << _transform(1, 3) << ' ' << _transform(2, 3) << ' ' << quaternion.x() << ' '
         << quaternion.y() << ' ' << quaternion.z() << ' ' << quaternion.w()
         << " 100 0 0 0 0 0 100 0 0 0 0 100 0 0 0 100 0 0 100 0 100\n";
  return stream.str();
}

void writeGraph(const SessionData& _session, const std::filesystem::path& _path) {
  std::ofstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to write graph: " + _path.string());
  }
  stream << std::fixed << std::setprecision(9);
  for (const Frame& frame : _session.frames_) {
    const Eigen::Quaterniond quaternion(frame.pose_.transform_.block<3, 3>(0, 0));
    stream << "VERTEX_SE3:QUAT " << frame.index_ << ' ' << frame.pose_.transform_(0, 3) << ' '
           << frame.pose_.transform_(1, 3) << ' ' << frame.pose_.transform_(2, 3) << ' '
           << quaternion.x() << ' ' << quaternion.y() << ' ' << quaternion.z() << ' '
           << quaternion.w() << '\n';
  }

  if (_session.graph_edges_.empty()) {
    for (std::size_t index = 1; index < _session.frames_.size(); ++index) {
      stream << edgeLine(index - 1, index,
                         _session.frames_[index - 1].pose_.transform_.inverse() *
                             _session.frames_[index].pose_.transform_);
    }
  } else {
    for (const GraphEdge& edge : _session.graph_edges_) {
      stream << edgeLine(edge.source_index_, edge.target_index_, edge.transform_);
    }
  }
  if (_session.graph_edges_.empty()) {
    for (const LoopClosure& loop : _session.loop_closures_) {
      if (loop.accepted_) {
        stream << edgeLine(loop.source_index_, loop.target_index_, loop.transform_);
      }
    }
  }
}

PointCloudPtr mergeMaps(const std::vector<SessionData>& _sessions) {
  PointCloudPtr merged(new PointCloud);
  for (const SessionData& session : _sessions) {
    if (session.global_map_) {
      *merged += *session.global_map_;
    }
  }
  return merged;
}

std::pair<double, double> translationChanges(const SessionData& _before,
                                             const SessionData& _after) {
  const std::size_t count = std::min(_before.frames_.size(), _after.frames_.size());
  if (count == 0) {
    return {0.0, 0.0};
  }
  double sum = 0.0;
  double maximum = 0.0;
  for (std::size_t index = 0; index < count; ++index) {
    const double change = (_before.frames_[index].pose_.transform_.block<3, 1>(0, 3) -
                           _after.frames_[index].pose_.transform_.block<3, 1>(0, 3))
                              .norm();
    sum += change;
    maximum = std::max(maximum, change);
  }
  return {sum / static_cast<double>(count), maximum};
}

std::size_t acceptedLoopCount(const SessionData& _session) {
  std::size_t count = 0;
  for (const LoopClosure& loop : _session.loop_closures_) {
    count += loop.accepted_ ? 1 : 0;
  }
  return count;
}

std::size_t convergedAlignmentCount(const std::vector<SessionAlignment>& _alignments) {
  std::size_t count = 0;
  for (const SessionAlignment& alignment : _alignments) {
    count += alignment.converged_ ? 1 : 0;
  }
  return count;
}

std::pair<double, std::size_t> truncatedMse(const PointCloudPtr& _source,
                                            const PointCloudPtr& _target,
                                            double _maximum_distance) {
  if (!_source || !_target || _source->empty() || _target->empty()) {
    return {0.0, 0};
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(_target);
  const float maximum_squared_distance = static_cast<float>(_maximum_distance * _maximum_distance);
  double squared_error_sum = 0.0;
  std::size_t correspondence_count = 0;
  std::vector<int> indices(1);
  std::vector<float> squared_distances(1);
  for (const pcl::PointXYZ& point : *_source) {
    if (tree.nearestKSearch(point, 1, indices, squared_distances) > 0 &&
        squared_distances.front() <= maximum_squared_distance) {
      squared_error_sum += squared_distances.front();
      ++correspondence_count;
    }
  }
  if (correspondence_count == 0) {
    return {0.0, 0};
  }
  return {squared_error_sum / static_cast<double>(correspondence_count), correspondence_count};
}

}  // namespace

void ResultIo::saveConfiguration(const std::filesystem::path& _dataset_path,
                                 const std::filesystem::path& _parameters_path,
                                 const std::filesystem::path& _directory) const {
  const std::filesystem::path config_directory = _directory / "config";
  std::filesystem::create_directories(config_directory);
  std::filesystem::copy_file(_dataset_path, config_directory / "dataset.yaml",
                             std::filesystem::copy_options::overwrite_existing);
  std::filesystem::copy_file(_parameters_path, config_directory / "parameters.yaml",
                             std::filesystem::copy_options::overwrite_existing);
}

void ResultIo::saveSingleSession(const SingleSessionResult& _result,
                                 const std::filesystem::path& _directory) const {
  const SessionIo session_io;
  session_io.save(_result.before_, _directory / "before");
  session_io.save(_result.after_, _directory / "after");
  writeGraph(_result.before_, _directory / "before" / "pose_graph.g2o");
  writeGraph(_result.after_, _directory / "after" / "pose_graph.g2o");

  const auto changes = translationChanges(_result.before_, _result.after_);
  std::ofstream comparison(_directory / "comparison.txt");
  comparison << std::fixed << std::setprecision(9) << "session " << _result.after_.name_ << '\n'
             << "frame_count " << _result.after_.frames_.size() << '\n'
             << "loop_candidate_count " << _result.after_.loop_closures_.size() << '\n'
             << "accepted_loop_count " << acceptedLoopCount(_result.after_) << '\n'
             << "mean_translation_change_m " << changes.first << '\n'
             << "max_translation_change_m " << changes.second << '\n'
             << "before_map_point_count "
             << (_result.before_.global_map_ ? _result.before_.global_map_->size() : 0) << '\n'
             << "after_map_point_count "
             << (_result.after_.global_map_ ? _result.after_.global_map_->size() : 0) << '\n';
}

void ResultIo::saveMultiSession(const MultiSessionResult& _result,
                                const std::filesystem::path& _directory) const {
  const SessionIo session_io;
  for (std::size_t index = 0; index < _result.before_.size(); ++index) {
    session_io.save(_result.before_[index], _directory / "before" / _result.before_[index].name_);
    session_io.save(_result.after_[index], _directory / "after" / _result.after_[index].name_);
  }

  std::filesystem::create_directories(_directory);
  const PointCloudPtr before_map = mergeMaps(_result.before_);
  const auto before_overlap =
      _result.before_.size() >= 2
          ? truncatedMse(_result.before_[1].global_map_, _result.before_.front().global_map_, 4.0)
          : std::pair<double, std::size_t>{0.0, 0};
  const auto after_overlap =
      _result.after_.size() >= 2
          ? truncatedMse(_result.after_[1].global_map_, _result.after_.front().global_map_, 4.0)
          : std::pair<double, std::size_t>{0.0, 0};
  if (!before_map->empty()) {
    pcl::io::savePCDFileBinaryCompressed((_directory / "merged_before.pcd").string(), *before_map);
  }
  if (_result.merged_map_ && !_result.merged_map_->empty()) {
    pcl::io::savePCDFileBinaryCompressed((_directory / "merged_after.pcd").string(),
                                         *_result.merged_map_);
  }

  std::ofstream alignments(_directory / "alignments.txt");
  alignments << "source_session target_session method score score_valid converged transform_4x4\n"
             << std::fixed << std::setprecision(9);
  for (const SessionAlignment& alignment : _result.alignments_) {
    alignments << alignment.source_session_ << ' ' << alignment.target_session_ << ' '
               << alignment.method_ << ' ' << alignment.score_ << ' '
               << (alignment.score_valid_ ? 1 : 0) << ' ' << (alignment.converged_ ? 1 : 0);
    for (int row = 0; row < 4; ++row) {
      for (int column = 0; column < 4; ++column) {
        alignments << ' ' << alignment.transform_(row, column);
      }
    }
    alignments << '\n';
  }

  std::ofstream comparison(_directory / "comparison.txt");
  comparison << "session_count " << _result.after_.size() << '\n'
             << "alignment_count " << _result.alignments_.size() << '\n'
             << "converged_alignment_count " << convergedAlignmentCount(_result.alignments_) << '\n'
             << "before_merged_map_point_count " << before_map->size() << '\n'
             << "after_merged_map_point_count "
             << (_result.merged_map_ ? _result.merged_map_->size() : 0) << '\n'
             << "before_truncated_mse " << before_overlap.first << '\n'
             << "before_correspondence_count " << before_overlap.second << '\n'
             << "after_truncated_mse " << after_overlap.first << '\n'
             << "after_correspondence_count " << after_overlap.second << '\n';
  std::size_t accepted_inter_loop_count = 0;
  for (const InterSessionLoop& loop : _result.inter_session_loops_) {
    accepted_inter_loop_count += loop.accepted_ ? 1 : 0;
  }
  comparison << "inter_loop_candidate_count " << _result.inter_session_loops_.size() << '\n'
             << "accepted_inter_loop_count " << accepted_inter_loop_count << '\n';
  comparison << std::fixed << std::setprecision(9);
  for (const SessionAlignment& alignment : _result.alignments_) {
    comparison << "alignment " << alignment.source_session_ << " -> " << alignment.target_session_
               << " method " << alignment.method_ << " score ";
    if (alignment.score_valid_) {
      comparison << alignment.score_;
    } else {
      comparison << "n/a";
    }
    comparison << " converged " << (alignment.converged_ ? 1 : 0) << '\n';
  }

  std::ofstream loops(_directory / "inter_session_loops.csv");
  loops << "source_session,target_session,source_index,target_index,score,accepted";
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      loops << ",t" << row << column;
    }
  }
  loops << '\n' << std::fixed << std::setprecision(9);
  for (const InterSessionLoop& loop : _result.inter_session_loops_) {
    loops << loop.source_session_ << ',' << loop.target_session_ << ',' << loop.source_index_ << ','
          << loop.target_index_ << ',' << loop.score_ << ',' << (loop.accepted_ ? 1 : 0);
    for (int row = 0; row < 4; ++row) {
      for (int column = 0; column < 4; ++column) {
        loops << ',' << loop.transform_(row, column);
      }
    }
    loops << '\n';
  }
}

}  // namespace multi_mapcher
