#include "multi_mapcher/converted_dataset.h"

#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "multi_mapcher/session_io.h"

namespace multi_mapcher {
namespace {

struct LidarEvent {
  std::int64_t timestamp_ns_ = 0;
  std::filesystem::path relative_path_;
};

struct FrameTimestampLess {
  bool operator()(const Frame& _frame, double _value) const {
    return _frame.pose_.timestamp_ < _value;
  }
};

std::string normalizeSensor(const std::string& _sensor) {
  if (_sensor == "avia") {
    return "livox_avia";
  }
  return _sensor;
}

std::vector<LidarEvent> loadEvents(const std::filesystem::path& _timeline_path,
                                   const std::string& _sensor) {
  std::ifstream stream(_timeline_path);
  if (!stream) {
    throw std::runtime_error("Failed to open timeline: " + _timeline_path.string());
  }
  std::string line;
  std::getline(stream, line);
  std::vector<LidarEvent> events;
  while (std::getline(stream, line)) {
    std::istringstream values(line);
    std::string timestamp;
    std::string sensor;
    std::string relative_path;
    if (!std::getline(values, timestamp, ',') || !std::getline(values, sensor, ',') ||
        !std::getline(values, relative_path)) {
      continue;
    }
    if (!relative_path.empty() && relative_path.back() == '\r') {
      relative_path.pop_back();
    }
    if (sensor == _sensor) {
      events.push_back({std::stoll(timestamp), relative_path});
    }
  }
  if (events.empty()) {
    throw std::runtime_error("No timeline events for sensor: " + _sensor);
  }
  return events;
}

const Frame& nearestPose(const std::vector<Frame>& _frames, double _timestamp) {
  const auto upper =
      std::lower_bound(_frames.begin(), _frames.end(), _timestamp, FrameTimestampLess());
  if (upper == _frames.begin()) {
    return *upper;
  }
  if (upper == _frames.end()) {
    return _frames.back();
  }
  const Frame& before = *(upper - 1);
  return std::abs(before.pose_.timestamp_ - _timestamp) <=
                 std::abs(upper->pose_.timestamp_ - _timestamp)
             ? before
             : *upper;
}

}  // namespace

SessionData ConvertedDataset::load(const SessionInput& _input) const {
  if (_input.converted_dataset_path_.empty() || _input.sensor_.empty()) {
    throw std::invalid_argument(
        "converted_dataset_path and sensor are required for converted_dataset input");
  }

  const YAML::Node manifest =
      YAML::LoadFile((_input.converted_dataset_path_ / "manifest.yaml").string());
  const std::string sensor = normalizeSensor(_input.sensor_);
  const YAML::Node sensor_node = manifest["sensors"][sensor];
  if (!sensor_node) {
    throw std::runtime_error("Sensor is missing from manifest: " + sensor);
  }
  const std::string schema = sensor_node["format"].as<std::string>();
  const auto timeline_path =
      _input.converted_dataset_path_ / manifest["timeline"].as<std::string>();

  SessionInput pose_input = _input;
  pose_input.input_type_ = "legacy";
  pose_input.scan_format_ = ScanFormat::kNone;
  pose_input.global_map_path_.clear();
  const SessionIo session_io;
  const SessionData pose_session = session_io.load(pose_input);
  const std::vector<LidarEvent> events = loadEvents(timeline_path, sensor);

  SessionData session;
  session.name_ = _input.name_;
  session.frame_id_ = _input.frame_id_;
  session.global_map_.reset(new PointCloud);

  const std::size_t stride = std::max<std::size_t>(_input.frame_stride_, 1);
  for (std::size_t event_index = 0; event_index < events.size(); event_index += stride) {
    const LidarEvent& event = events[event_index];
    const double timestamp = static_cast<double>(event.timestamp_ns_) * 1e-9;
    const Frame& pose_frame = nearestPose(pose_session.frames_, timestamp);
    const auto difference_ns =
        static_cast<std::int64_t>(std::abs(pose_frame.pose_.timestamp_ - timestamp) * 1e9);
    if (difference_ns > _input.pose_time_tolerance_ns_) {
      continue;
    }

    Frame frame;
    frame.index_ = session.frames_.size();
    frame.pose_ = pose_frame.pose_;
    frame.pose_.timestamp_ = timestamp;
    frame.scan_path_ = _input.converted_dataset_path_ / event.relative_path_;
    frame.scan_schema_ = schema;
    session.frames_.push_back(std::move(frame));
    if (_input.maximum_frames_ > 0 && session.frames_.size() >= _input.maximum_frames_) {
      break;
    }
  }
  if (session.frames_.empty()) {
    throw std::runtime_error("No converted dataset frames matched the SLAM poses");
  }

  if (!_input.global_map_path_.empty() &&
      pcl::io::loadPCDFile(_input.global_map_path_.string(), *session.global_map_) != 0) {
    throw std::runtime_error("Failed to load global map: " + _input.global_map_path_.string());
  }
  return session;
}

}  // namespace multi_mapcher
