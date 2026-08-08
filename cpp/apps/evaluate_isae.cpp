#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/isae_evaluator.h"
#include "multi_mapcher/session_io.h"

namespace {

struct Arguments {
  std::filesystem::path dataset_path_;
  std::filesystem::path result_directory_;
};

Arguments parseArguments(int _argc, char** _argv) {
  Arguments arguments;
  for (int index = 1; index < _argc; ++index) {
    const std::string argument = _argv[index];
    if (argument == "--dataset" && index + 1 < _argc) {
      arguments.dataset_path_ = _argv[++index];
    } else if (argument == "--result-directory" && index + 1 < _argc) {
      arguments.result_directory_ = _argv[++index];
    } else {
      throw std::invalid_argument(
          "Usage: multi_mapcher_evaluate_isae --dataset FILE "
          "[--result-directory DIRECTORY]");
    }
  }
  if (arguments.dataset_path_.empty()) {
    throw std::invalid_argument("Dataset YAML path is required");
  }
  return arguments;
}

}  // namespace

int main(int _argc, char** _argv) {
  try {
    Arguments arguments = parseArguments(_argc, _argv);
    const multi_mapcher::DatasetConfig dataset =
        multi_mapcher::loadDatasetConfig(arguments.dataset_path_);
    if (arguments.result_directory_.empty()) {
      arguments.result_directory_ = dataset.output_directory_;
    }

    multi_mapcher::MultiSessionResult result;
    const multi_mapcher::SessionIo session_io;
    for (const multi_mapcher::SessionInput& input : dataset.sessions_) {
      result.before_.push_back(
          session_io.loadResult(arguments.result_directory_ / "before" / input.name_));
      result.after_.push_back(
          session_io.loadResult(arguments.result_directory_ / "after" / input.name_));
    }

    const multi_mapcher::IsaeEvaluator evaluator;
    const multi_mapcher::IsaeResult isae = evaluator.evaluate(result, dataset);
    evaluator.save(isae, arguments.result_directory_ / "isae.txt");
    std::cout << "iSAE before: " << isae.before_.translation_error_m_ << " m / "
              << isae.before_.rotation_error_deg_ << " deg\n"
              << "iSAE after: " << isae.after_.translation_error_m_ << " m / "
              << isae.after_.rotation_error_deg_ << " deg\n";
    return 0;
  } catch (const std::exception& _error) {
    std::cerr << "Error: " << _error.what() << '\n';
    return 1;
  }
}
