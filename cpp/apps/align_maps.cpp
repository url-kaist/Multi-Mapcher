#include <pcl/io/pcd_io.h>

#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/registration.h"

namespace {

struct Arguments {
  std::filesystem::path source_path_;
  std::filesystem::path target_path_;
  std::filesystem::path parameters_path_;
};

Arguments parseArguments(int _argc, char** _argv) {
  Arguments arguments;
  for (int index = 1; index < _argc; ++index) {
    const std::string argument = _argv[index];
    if (argument == "--source" && index + 1 < _argc) {
      arguments.source_path_ = _argv[++index];
    } else if (argument == "--target" && index + 1 < _argc) {
      arguments.target_path_ = _argv[++index];
    } else if (argument == "--parameters" && index + 1 < _argc) {
      arguments.parameters_path_ = _argv[++index];
    } else {
      throw std::invalid_argument(
          "Usage: multi_mapcher_align_maps --source FILE --target FILE --parameters FILE");
    }
  }
  if (arguments.source_path_.empty() || arguments.target_path_.empty() ||
      arguments.parameters_path_.empty()) {
    throw std::invalid_argument("Source, target, and parameter paths are required");
  }
  return arguments;
}

multi_mapcher::PointCloudPtr loadCloud(const std::filesystem::path& _path) {
  multi_mapcher::PointCloudPtr cloud(new multi_mapcher::PointCloud);
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(_path.string(), *cloud) != 0 || cloud->empty()) {
    throw std::runtime_error("Failed to load point cloud: " + _path.string());
  }
  return cloud;
}

}  // namespace

int main(int _argc, char** _argv) {
  try {
    const Arguments arguments = parseArguments(_argc, _argv);
    const multi_mapcher::PgoParameters parameters =
        multi_mapcher::loadPgoParameters(arguments.parameters_path_);
    multi_mapcher::RegistrationParameters registration = parameters.registration_;
    registration.voxel_size_ = parameters.initial_alignment_voxel_size_;
    const multi_mapcher::RegistrationResult result = multi_mapcher::Registration().align(
        loadCloud(arguments.source_path_), loadCloud(arguments.target_path_), registration);
    std::cout << std::fixed << std::setprecision(9) << "converged " << (result.converged_ ? 1 : 0)
              << '\n'
              << "score_valid " << (result.score_valid_ ? 1 : 0) << '\n'
              << "score " << result.score_ << '\n'
              << "transform\n"
              << result.transform_ << '\n';
    return result.converged_ ? 0 : 2;
  } catch (const std::exception& _error) {
    std::cerr << "Error: " << _error.what() << '\n';
    return 1;
  }
}
