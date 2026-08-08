#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/pgo.h"
#include "multi_mapcher/result_io.h"
#include "multi_mapcher/session_io.h"

namespace {

void require(bool _condition, const std::string& _message) {
  if (!_condition) {
    throw std::runtime_error(_message);
  }
}

multi_mapcher::SessionData makeSession(const std::string& _name,
                                       const Eigen::Vector3d& _translation) {
  const std::vector<Eigen::Vector3d> positions = {
      {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
  multi_mapcher::SessionData session;
  session.name_ = _name;
  session.global_map_.reset(new multi_mapcher::PointCloud);
  for (std::size_t index = 0; index < positions.size(); ++index) {
    multi_mapcher::Frame frame;
    frame.index_ = index;
    frame.pose_.timestamp_ = static_cast<double>(index);
    frame.pose_.transform_.block<3, 1>(0, 3) = positions[index] + _translation;
    frame.scan_.reset(new multi_mapcher::PointCloud);
    frame.scan_->emplace_back(0.0F, 0.0F, 0.0F);
    frame.scan_->emplace_back(0.1F, 0.0F, 0.0F);
    frame.scan_->emplace_back(0.0F, 0.1F, 0.0F);
    frame.scan_->emplace_back(0.0F, 0.0F, 0.1F);
    session.frames_.push_back(std::move(frame));
  }
  for (std::size_t index = 1; index < session.frames_.size(); ++index) {
    multi_mapcher::GraphEdge edge;
    edge.source_index_ = index - 1;
    edge.target_index_ = index;
    edge.transform_ = session.frames_[index - 1].pose_.transform_.inverse() *
                      session.frames_[index].pose_.transform_;
    session.graph_edges_.push_back(edge);
  }
  multi_mapcher::GraphEdge loop;
  loop.source_index_ = session.frames_.size() - 1;
  loop.target_index_ = 0;
  loop.transform_ = session.frames_.back().pose_.transform_.inverse() *
                    session.frames_.front().pose_.transform_;
  loop.loop_edge_ = true;
  session.graph_edges_.push_back(loop);
  return session;
}

bool hasLoopEdge(const multi_mapcher::SessionData& _session) {
  for (const multi_mapcher::GraphEdge& edge : _session.graph_edges_) {
    if (edge.loop_edge_) {
      return true;
    }
  }
  return false;
}

}  // namespace

int main() {
  const auto source_root = std::filesystem::path(MULTI_MAPCHER_SOURCE_DIR);
  const auto test_root =
      std::filesystem::temp_directory_path() / "multi_mapcher_pipeline_handoff_test";
  std::filesystem::remove_all(test_root);
  std::filesystem::create_directories(test_root);

  multi_mapcher::PgoParameters parameters =
      multi_mapcher::loadPgoParameters(source_root / "config/parameters/s2sub.yaml");
  parameters.loop_closure_.pose_voxel_size_ = 1.0e6;
  parameters.loop_closure_.minimum_time_separation_ = 1.0e6;
  parameters.initial_alignment_method_ = "synchronized_trajectory";
  parameters.trajectory_timestamp_tolerance_ = 0.01;
  parameters.map_voxel_size_ = 0.05;

  const std::vector<multi_mapcher::SessionData> inputs = {
      makeSession("central", Eigen::Vector3d::Zero()),
      makeSession("query", Eigen::Vector3d(5.0, -2.0, 1.0))};
  const multi_mapcher::SingleSessionPgo single_pgo;
  const multi_mapcher::ResultIo result_io;
  for (const multi_mapcher::SessionData& input : inputs) {
    const multi_mapcher::SingleSessionResult result = single_pgo.run(input, parameters);
    require(hasLoopEdge(result.after_), "Single-session result lost its loop graph");
    result_io.saveSingleSession(result, test_root / "single" / input.name_);
  }

  const auto central_after = test_root / "single/central/after";
  const auto query_after = test_root / "single/query/after";
  for (const auto& result_directory : {central_after, query_after}) {
    require(std::filesystem::exists(result_directory / "pose_graph.g2o"),
            "Single-session pose graph was not saved");
    require(std::filesystem::exists(result_directory / "global_map.pcd"),
            "Single-session global map was not saved");
    std::ifstream references(result_directory / "scan_references.csv");
    const std::string contents((std::istreambuf_iterator<char>(references)),
                               std::istreambuf_iterator<char>());
    require(contents.find("scans/000000.pcd") != std::string::npos,
            "Result-owned scan reference is not portable");
  }

  const auto dataset_path = test_root / "multi.yaml";
  {
    std::ofstream dataset(dataset_path);
    dataset << "mode: multi_session\n"
            << "output_directory: " << (test_root / "multi").string() << "\n"
            << "sessions:\n"
            << "  - name: central\n"
            << "    input_type: result\n"
            << "    result_directory: " << central_after.string() << "\n"
            << "  - name: query\n"
            << "    input_type: result\n"
            << "    result_directory: " << query_after.string() << "\n"
            << "isae:\n"
            << "  enabled: false\n";
  }

  const multi_mapcher::DatasetConfig dataset = multi_mapcher::loadDatasetConfig(dataset_path);
  std::vector<multi_mapcher::SessionData> loaded_sessions;
  for (const multi_mapcher::SessionInput& input : dataset.sessions_) {
    loaded_sessions.push_back(multi_mapcher::loadSession(input));
  }
  require(loaded_sessions.size() == 2, "Multi-session result inputs were not loaded");
  for (const multi_mapcher::SessionData& session : loaded_sessions) {
    require(hasLoopEdge(session), "Saved loop graph was not restored");
    require(session.global_map_ && !session.global_map_->empty(), "Saved map was not restored");
    require(multi_mapcher::SessionIo().loadFrameScan(session.frames_.front())->size() == 4,
            "Saved scan reference was not restored");
  }

  const multi_mapcher::MultiSessionResult multi_result =
      multi_mapcher::MultiSessionPgo().run(loaded_sessions, parameters);
  require(multi_result.after_.size() == 2, "Multi-session output count mismatch");
  require(multi_result.alignments_.size() == 1 && multi_result.alignments_.front().converged_,
          "Multi-session initial alignment failed");
  const Eigen::Vector3d central_position =
      multi_result.after_.front().frames_.front().pose_.transform_.block<3, 1>(0, 3);
  const Eigen::Vector3d query_position =
      multi_result.after_[1].frames_.front().pose_.transform_.block<3, 1>(0, 3);
  require((central_position - query_position).norm() < 1.0e-5,
          "Multi-session anchor did not align the synthetic sessions");

  result_io.saveMultiSession(multi_result, dataset.output_directory_);
  require(std::filesystem::exists(dataset.output_directory_ / "comparison.txt"),
          "Multi-session comparison was not saved");
  require(std::filesystem::exists(dataset.output_directory_ / "alignments.txt"),
          "Multi-session alignments were not saved");
  require(std::filesystem::exists(dataset.output_directory_ / "merged_after.pcd"),
          "Multi-session merged map was not saved");
  require(std::filesystem::exists(dataset.output_directory_ / "after/central/poses.txt"),
          "Multi-session central trajectory was not saved");
  require(std::filesystem::exists(dataset.output_directory_ / "after/query/poses.txt"),
          "Multi-session query trajectory was not saved");

  std::vector<multi_mapcher::SessionData> pose_only = loaded_sessions;
  pose_only.back().graph_edges_.erase(
      pose_only.back().graph_edges_.begin() +
          static_cast<std::ptrdiff_t>(pose_only.back().frames_.size() - 1),
      pose_only.back().graph_edges_.end());
  bool pose_only_rejected = false;
  try {
    static_cast<void>(multi_mapcher::MultiSessionPgo().run(pose_only, parameters));
  } catch (const std::invalid_argument&) {
    pose_only_rejected = true;
  }
  require(pose_only_rejected, "Pose-only multi-session input was not rejected");

  std::filesystem::remove_all(test_root);
  return 0;
}
