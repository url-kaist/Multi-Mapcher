#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "multi_mapcher/data_types.h"

namespace multi_mapcher {

class SessionIo {
 public:
  /**
   * @brief Loads a session from an existing SLAM result.
   * @param _input Session paths and input formats.
   * @return Loaded session data.
   */
  SessionData load(const SessionInput& _input) const;

  /**
   * @brief Loads a session saved by Multi-Mapcher.
   * @param _directory Session result directory.
   * @return Loaded session data.
   */
  SessionData loadResult(const std::filesystem::path& _directory) const;

  /**
   * @brief Saves a complete session result.
   * @param _session Session data to save.
   * @param _directory Output session directory.
   * @return Nothing.
   */
  void save(const SessionData& _session, const std::filesystem::path& _directory) const;

  /**
   * @brief Loads a frame scan on demand.
   * @param _frame Frame containing a scan path and schema.
   * @return Loaded point cloud.
   */
  PointCloudPtr loadFrameScan(const Frame& _frame) const;

 private:
  /**
   * @brief Loads poses in timestamp, translation, and quaternion order.
   * @param _path Pose text file path.
   * @return Parsed poses.
   */
  std::vector<Pose> loadTumPoses(const std::filesystem::path& _path) const;

  /**
   * @brief Loads XYZ and WXYZ quaternion poses with optional timestamps.
   * @param _path Pose text file path.
   * @param _timestamp_path TUM file used only for timestamps.
   * @return Parsed poses.
   */
  std::vector<Pose> loadXyzQuaternionWxyzPoses(const std::filesystem::path& _path,
                                               const std::filesystem::path& _timestamp_path) const;

  /**
   * @brief Loads a numbered scan file.
   * @param _path Scan file path.
   * @param _format Scan serialization format.
   * @return Loaded point cloud.
   */
  PointCloudPtr loadScan(const std::filesystem::path& _path, ScanFormat _format) const;

  /**
   * @brief Builds a numbered scan filename.
   * @param _index Scan index.
   * @param _width Zero-padded index width.
   * @param _extension Filename extension.
   * @return Scan filename.
   */
  std::string scanFilename(std::size_t _index, int _width, const std::string& _extension) const;
};

/**
 * @brief Loads any supported session input type.
 * @param _input Session input configuration.
 * @return Loaded legacy, converted-dataset, or saved-result session.
 */
SessionData loadSession(const SessionInput& _input);

}  // namespace multi_mapcher
