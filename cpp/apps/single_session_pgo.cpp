#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/pgo.h"
#include "multi_mapcher/result_io.h"
#include "multi_mapcher/session_io.h"

namespace {

struct Arguments {
  std::filesystem::path dataset_path_;
  std::filesystem::path parameters_path_;
};

Arguments parseArguments(int _argc, char** _argv) {
  Arguments arguments;
  for (int index = 1; index < _argc; ++index) {
    const std::string argument = _argv[index];
    if (argument == "--dataset" && index + 1 < _argc) {
      arguments.dataset_path_ = _argv[++index];
    } else if (argument == "--parameters" && index + 1 < _argc) {
      arguments.parameters_path_ = _argv[++index];
    } else {
      throw std::invalid_argument(
          "Usage: multi_mapcher_single_session --dataset FILE --parameters FILE");
    }
  }
  if (arguments.dataset_path_.empty() || arguments.parameters_path_.empty()) {
    throw std::invalid_argument("Both YAML paths are required");
  }
  return arguments;
}

}  // namespace

int main(int _argc, char** _argv) {
  try {
    const Arguments arguments = parseArguments(_argc, _argv);
    const multi_mapcher::DatasetConfig dataset =
        multi_mapcher::loadDatasetConfig(arguments.dataset_path_);
    const multi_mapcher::PgoParameters parameters =
        multi_mapcher::loadPgoParameters(arguments.parameters_path_);
    const multi_mapcher::SingleSessionPgo pgo;
    const multi_mapcher::ResultIo result_io;
    result_io.saveConfiguration(arguments.dataset_path_, arguments.parameters_path_,
                                dataset.output_directory_);
    for (const multi_mapcher::SessionInput& input : dataset.sessions_) {
      std::cout << "Single-session PGO: " << input.name_ << '\n';
      const auto result = pgo.run(multi_mapcher::loadSession(input), parameters);
      result_io.saveSingleSession(result, dataset.output_directory_ / input.name_);
      std::cout << "Saved: " << dataset.output_directory_ / input.name_ << '\n';
    }
    return 0;
  } catch (const std::exception& _error) {
    std::cerr << "Error: " << _error.what() << '\n';
    return 1;
  }
}
