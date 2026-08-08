#pragma once

#include <filesystem>
#include <string>

#include "multi_mapcher/pgo.h"

namespace multi_mapcher {

struct IsaeStageResult {
  Eigen::Matrix4d error_transform_ = Eigen::Matrix4d::Identity();
  double translation_error_m_ = 0.0;
  double rotation_error_deg_ = 0.0;
  std::size_t central_correspondence_count_ = 0;
  std::size_t query_correspondence_count_ = 0;
};

struct IsaeResult {
  std::string central_session_;
  std::string query_session_;
  std::string gt_world_transform_source_;
  Eigen::Matrix4d gt_world_transform_ = Eigen::Matrix4d::Identity();
  IsaeStageResult before_;
  IsaeStageResult after_;
};

class IsaeEvaluator {
 public:
  /**
   * @brief Computes before and after inter-session alignment error.
   * @param _result Multi-session optimization result.
   * @param _dataset Dataset and GT configuration.
   * @return iSAE comparison.
   */
  IsaeResult evaluate(const MultiSessionResult& _result, const DatasetConfig& _dataset) const;

  /**
   * @brief Writes an iSAE comparison to a text file.
   * @param _result Evaluation result.
   * @param _path Output text path.
   * @return Nothing.
   */
  void save(const IsaeResult& _result, const std::filesystem::path& _path) const;
};

}  // namespace multi_mapcher
