#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace multi_mapcher {

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
using PointCloudPtr = PointCloud::Ptr;

struct Pose {
  double timestamp_ = 0.0;
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
};

struct Frame {
  std::size_t index_ = 0;
  Pose pose_;
  PointCloudPtr scan_;
  std::filesystem::path scan_path_;
  std::string scan_schema_;
};

struct LoopClosure {
  std::size_t source_index_ = 0;
  std::size_t target_index_ = 0;
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
  double score_ = 0.0;
  bool accepted_ = false;
};

struct GraphEdge {
  std::size_t source_index_ = 0;
  std::size_t target_index_ = 0;
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
  bool loop_edge_ = false;
};

struct SessionData {
  std::string name_;
  std::string frame_id_ = "map";
  std::vector<Frame> frames_;
  std::vector<GraphEdge> graph_edges_;
  std::vector<LoopClosure> loop_closures_;
  PointCloudPtr global_map_;
};

enum class ScanFormat {
  kPcd,
  kBinXyz,
  kBinXyzi,
  kNone,
};

enum class PoseFormat {
  kTum,
  kXyzQuaternionWxyz,
};

struct SessionInput {
  std::string name_;
  std::string input_type_ = "legacy";
  std::filesystem::path converted_dataset_path_;
  std::filesystem::path result_directory_;
  std::string sensor_;
  std::filesystem::path pose_path_;
  std::filesystem::path timestamp_path_;
  std::filesystem::path scan_directory_;
  std::filesystem::path global_map_path_;
  std::filesystem::path g2o_path_;
  std::filesystem::path ground_truth_path_;
  ScanFormat scan_format_ = ScanFormat::kPcd;
  PoseFormat pose_format_ = PoseFormat::kTum;
  std::string scan_extension_ = ".pcd";
  int scan_index_width_ = 6;
  std::size_t frame_stride_ = 1;
  std::size_t maximum_frames_ = 0;
  std::int64_t pose_time_tolerance_ns_ = 100000000;
  bool load_g2o_loop_edges_ = false;
  std::string frame_id_ = "map";
};

struct IsaeConfig {
  bool enabled_ = false;
  std::string central_session_;
  std::string query_session_;
  double timestamp_tolerance_ = 0.2;
  bool has_gt_world_transform_ = false;
  Eigen::Matrix4d gt_world_transform_ = Eigen::Matrix4d::Identity();
};

struct DatasetConfig {
  std::string mode_ = "single_session";
  std::filesystem::path output_directory_;
  std::vector<SessionInput> sessions_;
  IsaeConfig isae_;
};

struct RegistrationParameters {
  double voxel_size_ = 0.3;
  double max_correspondence_distance_ = 2.0;
  int maximum_iterations_ = 64;
  double fitness_score_distance_ = 4.0;
  std::string refinement_method_ = "gicp";
  bool use_quatro_ = true;
  int maximum_correspondences_ = 5000;
  double normal_radius_gain_ = 3.0;
  double fpfh_radius_gain_ = 5.0;
  double robin_noise_bound_gain_ = 1.0;
  double solver_noise_bound_gain_ = 0.75;
};

struct LoopClosureParameters {
  double search_radius_ = 30.0;
  double minimum_time_separation_ = 60.0;
  double pose_voxel_size_ = 1.0;
  double intra_session_acceptance_score_ = 0.5;
  double inter_session_acceptance_score_ = 0.4;
  std::size_t history_cloud_size_ = 25;
  std::size_t history_cloud_stride_ = 5;
  std::size_t inter_session_source_history_size_ = 0;
  std::size_t inter_session_history_size_ = 5;
  std::size_t inter_session_history_stride_ = 1;
  std::string inter_session_registration_method_ = "gicp";
};

struct PgoParameters {
  RegistrationParameters registration_;
  LoopClosureParameters loop_closure_;
  std::size_t number_of_threads_ = 0;
  std::size_t map_frame_stride_ = 1;
  double map_voxel_size_ = 0.3;
  double initial_alignment_voxel_size_ = 0.5;
  double single_session_submap_voxel_size_ = 0.4;
  double single_session_odometry_variance_ = 1e-8;
  double inter_session_submap_voxel_size_ = 0.3;
  double inter_session_odometry_variance_ = 1e-6;
  double inter_session_max_correspondence_distance_ = 100.0;
  double inter_session_fitness_score_distance_ = 0.0;
  double inter_session_search_radius_ = 10.0;
  std::string initial_alignment_method_ = "kiss_matcher";
  double trajectory_timestamp_tolerance_ = 0.2;
};

}  // namespace multi_mapcher
