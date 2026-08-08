#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/pgo_utils.h"
#include "multi_mapcher/session_io.h"

namespace {

struct Arguments {
  std::filesystem::path dataset_path_;
  bool dry_run_ = false;
  bool build_map_ = false;
  double map_voxel_size_ = 0.5;
  std::size_t map_frame_stride_ = 1;
};

std::size_t graphLoopCount(const multi_mapcher::SessionData& _session) {
  std::size_t count = 0;
  for (const multi_mapcher::GraphEdge& edge : _session.graph_edges_) {
    count += edge.loop_edge_ ? 1 : 0;
  }
  return count;
}

std::size_t acceptedLoopCount(const multi_mapcher::SessionData& _session) {
  std::size_t count = 0;
  for (const multi_mapcher::LoopClosure& loop : _session.loop_closures_) {
    count += loop.accepted_ ? 1 : 0;
  }
  return count;
}

Arguments parseArguments(int _argc, char** _argv) {
  Arguments arguments;
  for (int index = 1; index < _argc; ++index) {
    const std::string argument = _argv[index];
    if (argument == "--dataset" && index + 1 < _argc) {
      arguments.dataset_path_ = _argv[++index];
    } else if (argument == "--dry-run") {
      arguments.dry_run_ = true;
    } else if (argument == "--build-map") {
      arguments.build_map_ = true;
    } else if (argument == "--map-voxel-size" && index + 1 < _argc) {
      arguments.map_voxel_size_ = std::stod(_argv[++index]);
    } else if (argument == "--map-frame-stride" && index + 1 < _argc) {
      arguments.map_frame_stride_ = std::stoul(_argv[++index]);
    } else {
      throw std::invalid_argument(
          "Usage: multi_mapcher_prepare_session --dataset FILE [--dry-run] [--build-map] "
          "[--map-voxel-size VALUE] [--map-frame-stride VALUE]");
    }
  }
  if (arguments.dataset_path_.empty()) {
    throw std::invalid_argument("The --dataset option is required");
  }
  if (arguments.map_frame_stride_ == 0) {
    throw std::invalid_argument("The map frame stride must be greater than zero");
  }
  return arguments;
}

}  // namespace

int main(int _argc, char** _argv) {
  try {
    const Arguments arguments = parseArguments(_argc, _argv);
    const multi_mapcher::DatasetConfig config =
        multi_mapcher::loadDatasetConfig(arguments.dataset_path_);
    const multi_mapcher::SessionIo session_io;
    for (const multi_mapcher::SessionInput& input : config.sessions_) {
      std::cout << "Loading session: " << input.name_ << '\n';
      multi_mapcher::SessionData session = multi_mapcher::loadSession(input);
      if (arguments.build_map_) {
        session.global_map_ = multi_mapcher::PgoUtils::buildMap(session, arguments.map_voxel_size_,
                                                                arguments.map_frame_stride_);
      }
      std::cout << "  poses: " << session.frames_.size() << '\n';
      std::cout << "  graph edges: " << session.graph_edges_.size() << '\n';
      std::cout << "  graph loop edges: " << graphLoopCount(session) << '\n';
      std::cout << "  loop records: " << session.loop_closures_.size() << '\n';
      std::cout << "  accepted loop records: " << acceptedLoopCount(session) << '\n';
      std::cout << "  map points: " << (session.global_map_ ? session.global_map_->size() : 0)
                << '\n';
      if (input.input_type_ == "result" && graphLoopCount(session) == 0) {
        std::cerr << "  Warning: saved result has no intra-session loop constraint; "
                     "multi-session PGO may deform this trajectory.\n";
      }
      if (!session.frames_.empty() && !session.frames_.front().scan_path_.empty()) {
        const auto scan = session_io.loadFrameScan(session.frames_.front());
        std::cout << "  first scan points: " << scan->size() << '\n';
      }
      if (!arguments.dry_run_) {
        const auto output_directory = config.output_directory_ / input.name_;
        session_io.save(session, output_directory);
        std::cout << "  saved: " << output_directory << '\n';
      }
    }
    return 0;
  } catch (const std::exception& _error) {
    std::cerr << "Error: " << _error.what() << '\n';
    return 1;
  }
}
