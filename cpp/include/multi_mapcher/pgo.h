#pragma once

#include <string>
#include <vector>

#include "multi_mapcher/data_types.h"

namespace multi_mapcher {

struct SingleSessionResult {
  SessionData before_;
  SessionData after_;
};

struct SessionAlignment {
  std::string source_session_;
  std::string target_session_;
  std::string method_;
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
  double score_ = 0.0;
  bool score_valid_ = false;
  bool converged_ = false;
};

struct InterSessionLoop {
  std::string source_session_;
  std::string target_session_;
  std::size_t source_index_ = 0;
  std::size_t target_index_ = 0;
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
  double score_ = 0.0;
  bool accepted_ = false;
};

struct MultiSessionResult {
  std::vector<SessionData> before_;
  std::vector<SessionData> after_;
  std::vector<SessionAlignment> alignments_;
  std::vector<InterSessionLoop> inter_session_loops_;
  PointCloudPtr merged_map_;
};

class SingleSessionPgo {
 public:
  /**
   * @brief Runs loop detection and pose graph optimization for one session.
   * @param _session Input SLAM session.
   * @param _parameters Shared PGO parameters.
   * @return Before and after session data.
   */
  SingleSessionResult run(const SessionData& _session, const PgoParameters& _parameters) const;
};

class MultiSessionPgo {
 public:
  /**
   * @brief Aligns sessions and optimizes a session-level pose graph.
   * @param _sessions Existing or single-session optimized results.
   * @param _parameters Shared PGO parameters.
   * @return Before and after sessions, alignments, and merged map.
   */
  MultiSessionResult run(const std::vector<SessionData>& _sessions,
                         const PgoParameters& _parameters) const;
};

}  // namespace multi_mapcher
