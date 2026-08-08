#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/isae_evaluator.h"
#include "multi_mapcher/pgo.h"
#include "multi_mapcher/result_io.h"
#include "multi_mapcher/session_io.h"

namespace {

struct Arguments {
  std::filesystem::path dataset_path_;
  std::filesystem::path parameters_path_;
};

std::size_t graphLoopCount(const multi_mapcher::SessionData& _session) {
  std::size_t count = 0;
  for (const multi_mapcher::GraphEdge& edge : _session.graph_edges_) {
    count += edge.loop_edge_ ? 1 : 0;
  }
  return count;
}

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
          "Usage: multi_mapcher_multi_session --dataset FILE --parameters FILE");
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
    std::vector<multi_mapcher::SessionData> sessions;
    for (const multi_mapcher::SessionInput& input : dataset.sessions_) {
      std::cout << "Loading: " << input.name_ << '\n';
      multi_mapcher::SessionData session = multi_mapcher::loadSession(input);
      const std::size_t loop_count = graphLoopCount(session);
      std::cout << "  poses: " << session.frames_.size() << ", graph loop edges: " << loop_count
                << '\n';
      if (loop_count == 0) {
        std::cerr << "Warning: session '" << session.name_
                  << "' has no intra-session loop constraint. Multi-session optimization may "
                     "deform or collapse its pose graph; use a verified single-session after/ "
                     "result or provide a G2O graph with loop edges.\n";
      }
      sessions.push_back(std::move(session));
    }
    const auto result = multi_mapcher::MultiSessionPgo().run(sessions, parameters);
    const multi_mapcher::ResultIo result_io;
    result_io.saveConfiguration(arguments.dataset_path_, arguments.parameters_path_,
                                dataset.output_directory_);
    result_io.saveMultiSession(result, dataset.output_directory_);
    if (dataset.isae_.enabled_) {
      const multi_mapcher::IsaeEvaluator evaluator;
      const multi_mapcher::IsaeResult isae = evaluator.evaluate(result, dataset);
      evaluator.save(isae, dataset.output_directory_ / "isae.txt");
      std::cout << "iSAE after: " << isae.after_.translation_error_m_ << " m / "
                << isae.after_.rotation_error_deg_ << " deg\n";
    }
    std::cout << "Saved: " << dataset.output_directory_ << '\n';
    return 0;
  } catch (const std::exception& _error) {
    std::cerr << "Error: " << _error.what() << '\n';
    return 1;
  }
}
