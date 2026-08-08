#pragma once

#include <filesystem>

#include "multi_mapcher/data_types.h"

namespace multi_mapcher {

/**
 * @brief Loads dataset paths and formats from a YAML file.
 * @param _path Dataset YAML path.
 * @return Parsed dataset configuration.
 */
DatasetConfig loadDatasetConfig(const std::filesystem::path& _path);

/**
 * @brief Loads algorithm parameters from a YAML file.
 * @param _path Parameter YAML path.
 * @return Parsed PGO parameters.
 */
PgoParameters loadPgoParameters(const std::filesystem::path& _path);

/**
 * @brief Converts a scan format name to its enum value.
 * @param _value Scan format name.
 * @return Parsed scan format.
 */
ScanFormat parseScanFormat(const std::string& _value);

/**
 * @brief Converts a pose format name to its enum value.
 * @param _value Pose format name.
 * @return Parsed pose format.
 */
PoseFormat parsePoseFormat(const std::string& _value);

}  // namespace multi_mapcher
