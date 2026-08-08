#include "multi_mapcher/session_io.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/isae_evaluator.h"
#include "multi_mapcher/pgo_utils.h"
#include "multi_mapcher/registration.h"

namespace {

void require(bool _condition, const std::string& _message) {
  if (!_condition) {
    throw std::runtime_error(_message);
  }
}

}  // namespace

int main() {
  const auto source_root = std::filesystem::path(MULTI_MAPCHER_SOURCE_DIR);
  const multi_mapcher::PgoParameters s2sub =
      multi_mapcher::loadPgoParameters(source_root / "config/parameters/s2sub.yaml");
  require(s2sub.loop_closure_.inter_session_registration_method_ == "gicp",
          "S2Sub preset method mismatch");
  const multi_mapcher::PgoParameters sub2sub =
      multi_mapcher::loadPgoParameters(source_root / "config/parameters/sub2sub.yaml");
  require(sub2sub.loop_closure_.inter_session_registration_method_ == "kiss_matcher",
          "Sub2Sub preset method mismatch");

  multi_mapcher::PointCloudPtr wide_cloud(new multi_mapcher::PointCloud);
  wide_cloud->emplace_back(-500.0F, -500.0F, -10.0F);
  wide_cloud->emplace_back(500.0F, 500.0F, 10.0F);
  wide_cloud->emplace_back(500.01F, 500.01F, 10.01F);
  const multi_mapcher::PointCloudPtr wide_filtered =
      multi_mapcher::PgoUtils::voxelize(wide_cloud, 0.15);
  require(wide_filtered->size() == 2, "Wide-map voxelization mismatch");

  multi_mapcher::RegistrationParameters small_gicp_parameters;
  small_gicp_parameters.voxel_size_ = 0.0;
  small_gicp_parameters.refinement_method_ = "gicp";
  const multi_mapcher::RegistrationResult small_gicp =
      multi_mapcher::Registration().alignFromInitial(
          wide_cloud, wide_cloud, Eigen::Matrix4d::Identity(), small_gicp_parameters);
  require(!small_gicp.converged_, "Undersized GICP input was not rejected");
  require(!small_gicp.score_valid_, "Undersized GICP score should be invalid");

  multi_mapcher::SessionData submap_session;
  for (std::size_t index = 0; index < 2; ++index) {
    multi_mapcher::Frame submap_frame;
    submap_frame.index_ = index;
    submap_frame.pose_.transform_(0, 3) = 4.0;
    submap_frame.scan_.reset(new multi_mapcher::PointCloud);
    submap_frame.scan_->emplace_back(0.1F + static_cast<float>(index) * 0.2F, 0.2F, 0.3F);
    submap_session.frames_.push_back(submap_frame);
  }
  const multi_mapcher::PointCloudPtr streamed_submap =
      multi_mapcher::PgoUtils::buildHistorySubmap(submap_session, 0, 0, 2, 1, 1.0);
  require(streamed_submap->size() == 1, "Streamed history submap voxel count mismatch");
  require(std::abs(streamed_submap->front().x - 4.2F) < 1e-5F,
          "Streamed history submap centroid mismatch");

  const auto root = std::filesystem::temp_directory_path() / "multi_mapcher_session_io_test";
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);

  const auto invalid_parameters_path = root / "invalid_parameters.yaml";
  {
    std::ofstream invalid_parameters(invalid_parameters_path);
    invalid_parameters << "loop_closure:\n  pose_voxel_size: -1\n";
  }
  bool invalid_parameters_rejected = false;
  try {
    static_cast<void>(multi_mapcher::loadPgoParameters(invalid_parameters_path));
  } catch (const std::invalid_argument&) {
    invalid_parameters_rejected = true;
  }
  require(invalid_parameters_rejected, "Invalid parameter YAML was not rejected");

  const auto invalid_dataset_path = root / "invalid_dataset.yaml";
  {
    std::ofstream invalid_dataset(invalid_dataset_path);
    invalid_dataset << "mode: single_session\n"
                    << "output_directory: /tmp/result\n"
                    << "sessions:\n"
                    << "  - name: invalid\n"
                    << "    input_type: unknown\n"
                    << "    pose_path: /tmp/poses.txt\n";
  }
  bool invalid_dataset_rejected = false;
  try {
    static_cast<void>(multi_mapcher::loadDatasetConfig(invalid_dataset_path));
  } catch (const std::invalid_argument&) {
    invalid_dataset_rejected = true;
  }
  require(invalid_dataset_rejected, "Invalid dataset YAML was not rejected");

  multi_mapcher::SessionData input;
  input.name_ = "test_session";
  input.global_map_.reset(new multi_mapcher::PointCloud);
  input.global_map_->emplace_back(1.0F, 2.0F, 3.0F);

  for (std::size_t index = 0; index < 3; ++index) {
    multi_mapcher::Frame frame;
    frame.index_ = index;
    frame.pose_.timestamp_ = 1.25 + static_cast<double>(index);
    frame.pose_.transform_(0, 3) = 4.0 + static_cast<double>(index);
    if (index == 0) {
      frame.scan_.reset(new multi_mapcher::PointCloud);
      frame.scan_->emplace_back(0.1F, 0.2F, 0.3F);
    }
    input.frames_.push_back(frame);
  }

  multi_mapcher::LoopClosure loop;
  loop.source_index_ = 0;
  loop.target_index_ = 2;
  loop.score_ = 0.25;
  loop.accepted_ = true;
  input.loop_closures_.push_back(loop);

  const multi_mapcher::SessionIo io;
  io.save(input, root);
  {
    std::ofstream graph(root / "pose_graph.g2o");
    graph << "VERTEX_SE3:QUAT 0 4 0 0 0 0 0 1\n"
          << "VERTEX_SE3:QUAT 1 5 0 0 0 0 0 1\n"
          << "VERTEX_SE3:QUAT 2 6 0 0 0 0 0 1\n"
          << "EDGE_SE3:QUAT 0 1 1 0 0 0 0 0 1\n"
          << "EDGE_SE3:QUAT 1 2 1 0 0 0 0 0 1\n"
          << "EDGE_SE3:QUAT 0 2 2 0 0 0 0 0 1\n";
  }
  const multi_mapcher::SessionData output = io.loadResult(root);

  require(output.name_ == input.name_, "Session name mismatch");
  require(output.frames_.size() == 3, "Frame count mismatch");
  require(io.loadFrameScan(output.frames_.front())->size() == 1, "Scan count mismatch");
  require(output.global_map_->size() == 1, "Map count mismatch");
  require(output.loop_closures_.size() == 1, "Loop count mismatch");
  require(output.loop_closures_.front().accepted_, "Accepted loop mismatch");
  require(output.graph_edges_.size() == 3, "Saved graph edge count mismatch");
  require(output.graph_edges_.back().loop_edge_, "Saved graph loop edge mismatch");

  const std::vector<std::pair<std::string, std::size_t>> converted_schemas = {
      {"mulran_ouster", 16},
      {"helipr_ouster", 26},
      {"helipr_velodyne", 22},
      {"helipr_livox_avia", 19},
      {"semantic_kitti_velodyne", 16}};
  for (const auto& schema : converted_schemas) {
    const auto scan_path = root / (schema.first + ".bin");
    std::vector<char> bytes(schema.second, 0);
    const float xyz[3] = {1.0F, 2.0F, 3.0F};
    std::memcpy(bytes.data(), xyz, sizeof(xyz));
    std::ofstream scan(scan_path, std::ios::binary);
    scan.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    scan.close();

    multi_mapcher::Frame converted_frame;
    converted_frame.scan_path_ = scan_path;
    converted_frame.scan_schema_ = schema.first;
    const multi_mapcher::PointCloudPtr converted_cloud = io.loadFrameScan(converted_frame);
    require(converted_cloud->size() == 1, schema.first + " point count mismatch");
    require(std::abs(converted_cloud->front().x - 1.0F) < 1e-6F,
            schema.first + " x coordinate mismatch");
  }

  for (const std::size_t stride : {std::size_t{25}, std::size_t{29}}) {
    const auto scan_path = root / ("helipr_aeva_" + std::to_string(stride) + ".bin");
    std::vector<char> bytes(stride, 0);
    const float xyz[3] = {1.0F, 2.0F, 3.0F};
    std::memcpy(bytes.data(), xyz, sizeof(xyz));
    std::ofstream scan(scan_path, std::ios::binary);
    scan.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    scan.close();

    multi_mapcher::Frame converted_frame;
    converted_frame.scan_path_ = scan_path;
    converted_frame.scan_schema_ = "helipr_aeva";
    converted_frame.pose_.timestamp_ = stride == 29 ? 1691936558.0 : 1691936557.0;
    require(io.loadFrameScan(converted_frame)->size() == 1, "helipr_aeva point count mismatch");
  }

  const auto legacy_result_root = root / "legacy_result";
  io.save(input, legacy_result_root);
  const multi_mapcher::SessionData reconstructed_result = io.loadResult(legacy_result_root);
  require(reconstructed_result.graph_edges_.size() == 3,
          "Legacy result graph reconstruction count mismatch");
  require(reconstructed_result.graph_edges_.back().loop_edge_,
          "Legacy result loop reconstruction mismatch");

  multi_mapcher::SessionInput result_input;
  result_input.name_ = "renamed_result";
  result_input.input_type_ = "result";
  result_input.result_directory_ = root;
  const multi_mapcher::SessionData renamed_result = multi_mapcher::loadSession(result_input);
  require(renamed_result.name_ == result_input.name_, "Result input name override mismatch");

  const auto hba_pose_path = root / "hba_pose.txt";
  const auto timestamp_path = root / "timestamp_pose.txt";
  {
    std::ofstream hba_pose(hba_pose_path);
    hba_pose << "1 2 3 1 0 0 0\n"
             << "2 3 4 1 0 0 0\n";
    std::ofstream timestamp_pose(timestamp_path);
    timestamp_pose << "42 0 0 0 0 0 0 1\n"
                   << "43 0 0 0 0 0 0 1\n";
  }
  const auto g2o_path = root / "input.g2o";
  {
    std::ofstream g2o(g2o_path);
    g2o << "VERTEX_SE3:QUAT 0 10 20 30 0 0 0 1\n"
        << "VERTEX_SE3:QUAT 1 11 20 30 0 0 0 1\n"
        << "EDGE_SE3:QUAT 0 1 1 0 0 0 0 0 1\n";
  }
  multi_mapcher::SessionInput hba_input;
  hba_input.name_ = "hba";
  hba_input.pose_path_ = hba_pose_path;
  hba_input.timestamp_path_ = timestamp_path;
  hba_input.pose_format_ = multi_mapcher::PoseFormat::kXyzQuaternionWxyz;
  hba_input.scan_format_ = multi_mapcher::ScanFormat::kNone;
  hba_input.g2o_path_ = g2o_path;
  const multi_mapcher::SessionData hba_output = io.load(hba_input);
  require(hba_output.frames_.size() == 2, "HBA frame count mismatch");
  require(hba_output.frames_.front().pose_.timestamp_ == 42.0, "HBA timestamp mismatch");
  require(hba_output.frames_.front().pose_.transform_(0, 3) == 10.0, "G2O translation mismatch");
  require(hba_output.graph_edges_.size() == 1, "G2O edge count mismatch");

  const auto central_gt_path = root / "central_gt_ns.txt";
  const auto query_gt_path = root / "query_gt_ns.txt";
  {
    std::ofstream central_gt(central_gt_path);
    std::ofstream query_gt(query_gt_path);
    for (std::size_t index = 0; index < 3; ++index) {
      const auto timestamp_ns =
          1690000000000000000LL + static_cast<std::int64_t>(index) * 1000000000LL;
      central_gt << timestamp_ns << ' ' << index << " 0 0 0 0 0 1\n";
      query_gt << timestamp_ns << ' ' << index << " 0 0 0 0 0 1\n";
    }
  }

  multi_mapcher::SessionInput nanosecond_input;
  nanosecond_input.name_ = "nanosecond_tum";
  nanosecond_input.pose_path_ = central_gt_path;
  nanosecond_input.scan_format_ = multi_mapcher::ScanFormat::kNone;
  const multi_mapcher::SessionData nanosecond_session = io.load(nanosecond_input);
  require(std::abs(nanosecond_session.frames_.front().pose_.timestamp_ - 1690000000.0) < 1e-6,
          "Nanosecond TUM timestamp normalization mismatch");

  multi_mapcher::MultiSessionResult isae_input;
  multi_mapcher::SessionData central_session = nanosecond_session;
  central_session.name_ = "central";
  multi_mapcher::SessionData query_session = nanosecond_session;
  query_session.name_ = "query";
  isae_input.before_ = {central_session, query_session};
  isae_input.after_ = {central_session, query_session};

  multi_mapcher::DatasetConfig isae_dataset;
  multi_mapcher::SessionInput central_input;
  central_input.name_ = "central";
  central_input.ground_truth_path_ = central_gt_path;
  multi_mapcher::SessionInput query_input;
  query_input.name_ = "query";
  query_input.ground_truth_path_ = query_gt_path;
  isae_dataset.sessions_ = {central_input, query_input};
  isae_dataset.isae_.enabled_ = true;
  isae_dataset.isae_.central_session_ = "central";
  isae_dataset.isae_.query_session_ = "query";
  const multi_mapcher::IsaeResult isae =
      multi_mapcher::IsaeEvaluator().evaluate(isae_input, isae_dataset);
  require(isae.after_.central_correspondence_count_ == 3,
          "Nanosecond GT central correspondence mismatch");
  require(isae.after_.query_correspondence_count_ == 3,
          "Nanosecond GT query correspondence mismatch");
  require(isae.after_.translation_error_m_ < 1e-9, "Nanosecond GT iSAE translation mismatch");

  std::filesystem::remove_all(root);
  return 0;
}
