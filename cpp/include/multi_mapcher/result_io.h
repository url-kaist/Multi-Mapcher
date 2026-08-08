#pragma once

#include <filesystem>

#include "multi_mapcher/pgo.h"

namespace multi_mapcher {

class ResultIo {
 public:
  /**
   * @brief Copies the input YAML files into a result directory.
   * @param _dataset_path Dataset YAML path.
   * @param _parameters_path Parameter YAML path.
   * @param _directory Output directory.
   * @return Nothing.
   */
  void saveConfiguration(const std::filesystem::path& _dataset_path,
                         const std::filesystem::path& _parameters_path,
                         const std::filesystem::path& _directory) const;

  /**
   * @brief Saves single-session before and after comparison files.
   * @param _result Single-session result.
   * @param _directory Output directory.
   * @return Nothing.
   */
  void saveSingleSession(const SingleSessionResult& _result,
                         const std::filesystem::path& _directory) const;

  /**
   * @brief Saves multi-session before and after comparison files.
   * @param _result Multi-session result.
   * @param _directory Output directory.
   * @return Nothing.
   */
  void saveMultiSession(const MultiSessionResult& _result,
                        const std::filesystem::path& _directory) const;
};

}  // namespace multi_mapcher
