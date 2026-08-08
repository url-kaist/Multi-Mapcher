#include "multi_mapcher/session_io.h"

#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/converted_dataset.h"

namespace multi_mapcher {
namespace {

struct G2oData {
  std::vector<Pose> poses_;
  std::vector<GraphEdge> edges_;
};

double timestampSeconds(double _value) {
  constexpr double nanoseconds_threshold = 1e12;
  return std::abs(_value) >= nanoseconds_threshold ? _value * 1e-9 : _value;
}

Eigen::Matrix3d quaternionRotation(Eigen::Quaterniond _quaternion, const std::string& _context) {
  if (!_quaternion.coeffs().allFinite() || _quaternion.squaredNorm() <= 1e-12) {
    throw std::runtime_error("Invalid quaternion: " + _context);
  }
  _quaternion.normalize();
  return _quaternion.toRotationMatrix();
}

void writePoses(const std::vector<Frame>& _frames, const std::filesystem::path& _path) {
  std::ofstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to write poses: " + _path.string());
  }
  stream << std::fixed << std::setprecision(9);
  for (const Frame& frame : _frames) {
    const Eigen::Quaterniond quaternion(frame.pose_.transform_.block<3, 3>(0, 0));
    stream << frame.pose_.timestamp_ << ' ' << frame.pose_.transform_(0, 3) << ' '
           << frame.pose_.transform_(1, 3) << ' ' << frame.pose_.transform_(2, 3) << ' '
           << quaternion.x() << ' ' << quaternion.y() << ' ' << quaternion.z() << ' '
           << quaternion.w() << '\n';
  }
}

void writeLoopClosures(const std::vector<LoopClosure>& _loops, const std::filesystem::path& _path) {
  std::ofstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to write loop closures: " + _path.string());
  }
  stream << "source_index,target_index,score,accepted";
  for (int row = 0; row < 4; ++row) {
    for (int column = 0; column < 4; ++column) {
      stream << ",t" << row << column;
    }
  }
  stream << '\n' << std::fixed << std::setprecision(9);
  for (const LoopClosure& loop : _loops) {
    stream << loop.source_index_ << ',' << loop.target_index_ << ',' << loop.score_ << ','
           << (loop.accepted_ ? 1 : 0);
    for (int row = 0; row < 4; ++row) {
      for (int column = 0; column < 4; ++column) {
        stream << ',' << loop.transform_(row, column);
      }
    }
    stream << '\n';
  }
}

std::vector<LoopClosure> loadLoopClosures(const std::filesystem::path& _path) {
  std::vector<LoopClosure> loops;
  if (!std::filesystem::exists(_path)) {
    return loops;
  }
  std::ifstream stream(_path);
  std::string line;
  std::getline(stream, line);
  while (std::getline(stream, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream values(line);
    LoopClosure loop;
    int accepted = 0;
    values >> loop.source_index_ >> loop.target_index_ >> loop.score_ >> accepted;
    loop.accepted_ = accepted != 0;
    for (int row = 0; row < 4; ++row) {
      for (int column = 0; column < 4; ++column) {
        values >> loop.transform_(row, column);
      }
    }
    if (values) {
      loops.push_back(loop);
    }
  }
  return loops;
}

G2oData loadG2o(const std::filesystem::path& _path, bool _load_loop_edges) {
  std::ifstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to open G2O file: " + _path.string());
  }
  G2oData data;
  std::string line;
  while (std::getline(stream, line)) {
    std::istringstream values(line);
    std::string type;
    values >> type;
    if (type == "VERTEX_SE3:QUAT") {
      std::size_t index = 0;
      Eigen::Vector3d translation;
      Eigen::Quaterniond quaternion;
      values >> index >> translation.x() >> translation.y() >> translation.z() >> quaternion.x() >>
          quaternion.y() >> quaternion.z() >> quaternion.w();
      if (!values) {
        continue;
      }
      if (data.poses_.size() <= index) {
        data.poses_.resize(index + 1);
      }
      data.poses_[index].transform_.block<3, 3>(0, 0) =
          quaternionRotation(quaternion, _path.string());
      data.poses_[index].transform_.block<3, 1>(0, 3) = translation;
    } else if (type == "EDGE_SE3:QUAT") {
      GraphEdge edge;
      Eigen::Vector3d translation;
      Eigen::Quaterniond quaternion;
      values >> edge.source_index_ >> edge.target_index_ >> translation.x() >> translation.y() >>
          translation.z() >> quaternion.x() >> quaternion.y() >> quaternion.z() >> quaternion.w();
      if (!values) {
        continue;
      }
      edge.loop_edge_ = edge.target_index_ != edge.source_index_ + 1;
      if (edge.loop_edge_ && !_load_loop_edges) {
        continue;
      }
      edge.transform_.block<3, 3>(0, 0) = quaternionRotation(quaternion, _path.string());
      edge.transform_.block<3, 1>(0, 3) = translation;
      data.edges_.push_back(edge);
    }
  }
  return data;
}

std::vector<Frame> loadScanReferences(const std::filesystem::path& _path,
                                      const std::vector<Frame>& _frames) {
  std::vector<Frame> frames = _frames;
  if (!std::filesystem::exists(_path)) {
    return frames;
  }
  std::ifstream stream(_path);
  std::string line;
  std::getline(stream, line);
  while (std::getline(stream, line)) {
    std::istringstream values(line);
    std::string index_text;
    std::string timestamp_text;
    std::string schema;
    std::string path;
    if (!std::getline(values, index_text, ',') || !std::getline(values, timestamp_text, ',') ||
        !std::getline(values, schema, ',') || !std::getline(values, path)) {
      continue;
    }
    const std::size_t index = std::stoull(index_text);
    if (index < frames.size()) {
      frames[index].scan_schema_ = schema;
      const std::filesystem::path reference(path);
      frames[index].scan_path_ = reference.is_relative()
                                     ? (_path.parent_path() / reference).lexically_normal()
                                     : reference;
    }
  }
  return frames;
}

}  // namespace

SessionData SessionIo::load(const SessionInput& _input) const {
  SessionData session;
  session.name_ = _input.name_;
  session.frame_id_ = _input.frame_id_;
  session.global_map_.reset(new PointCloud);

  std::vector<Pose> poses =
      _input.pose_format_ == PoseFormat::kTum
          ? loadTumPoses(_input.pose_path_)
          : loadXyzQuaternionWxyzPoses(_input.pose_path_, _input.timestamp_path_);
  if (poses.empty()) {
    throw std::runtime_error("Pose file contains no poses: " + _input.pose_path_.string());
  }
  if (!_input.g2o_path_.empty()) {
    const G2oData g2o = loadG2o(_input.g2o_path_, _input.load_g2o_loop_edges_);
    if (g2o.poses_.size() == poses.size()) {
      for (std::size_t index = 0; index < poses.size(); ++index) {
        const double timestamp = poses[index].timestamp_;
        poses[index] = g2o.poses_[index];
        poses[index].timestamp_ = timestamp;
      }
    }
    session.graph_edges_ = g2o.edges_;
  }
  session.frames_.reserve(poses.size());
  for (std::size_t index = 0; index < poses.size(); ++index) {
    Frame frame;
    frame.index_ = index;
    frame.pose_ = poses[index];
    if (_input.scan_format_ != ScanFormat::kNone) {
      frame.scan_path_ = _input.scan_directory_ /
                         scanFilename(index, _input.scan_index_width_, _input.scan_extension_);
      frame.scan_schema_ =
          _input.scan_format_ == ScanFormat::kPcd
              ? "pcd"
              : (_input.scan_format_ == ScanFormat::kBinXyzi ? "bin_xyzi" : "bin_xyz");
    }
    session.frames_.push_back(std::move(frame));
  }

  if (!_input.global_map_path_.empty()) {
    if (pcl::io::loadPCDFile(_input.global_map_path_.string(), *session.global_map_) != 0) {
      throw std::runtime_error("Failed to load global map: " + _input.global_map_path_.string());
    }
  }
  return session;
}

SessionData SessionIo::loadResult(const std::filesystem::path& _directory) const {
  const YAML::Node metadata = YAML::LoadFile((_directory / "metadata.yaml").string());
  SessionInput input;
  input.name_ = metadata["name"].as<std::string>();
  input.frame_id_ = metadata["frame_id"].as<std::string>("map");
  input.pose_path_ = _directory / "poses.txt";
  input.pose_format_ = PoseFormat::kTum;
  input.scan_directory_ = _directory / "scans";
  input.scan_format_ = parseScanFormat(metadata["scan_format"].as<std::string>("pcd"));
  input.scan_extension_ = metadata["scan_extension"].as<std::string>(".pcd");
  input.scan_index_width_ = metadata["scan_index_width"].as<int>(6);
  const auto map_path = _directory / "global_map.pcd";
  if (std::filesystem::exists(map_path)) {
    input.global_map_path_ = map_path;
  }
  const auto graph_path = _directory / "pose_graph.g2o";
  if (std::filesystem::exists(graph_path)) {
    input.g2o_path_ = graph_path;
    input.load_g2o_loop_edges_ = true;
  }
  SessionData session = load(input);
  session.frames_ = loadScanReferences(_directory / "scan_references.csv", session.frames_);
  session.loop_closures_ = loadLoopClosures(_directory / "loop_closures.csv");

  // Older saved sessions may contain loop_closures.csv but no pose_graph.g2o.
  // Reconstruct the complete graph so accepted intra-session constraints are not
  // silently discarded when the session is reused by multi-session PGO.
  if (input.g2o_path_.empty() &&
      std::any_of(session.loop_closures_.begin(), session.loop_closures_.end(),
                  [](const LoopClosure& _loop) { return _loop.accepted_; })) {
    for (std::size_t index = 1; index < session.frames_.size(); ++index) {
      GraphEdge edge;
      edge.source_index_ = index - 1;
      edge.target_index_ = index;
      edge.transform_ = session.frames_[index - 1].pose_.transform_.inverse() *
                        session.frames_[index].pose_.transform_;
      session.graph_edges_.push_back(edge);
    }
    for (const LoopClosure& loop : session.loop_closures_) {
      if (!loop.accepted_) {
        continue;
      }
      GraphEdge edge;
      edge.source_index_ = loop.source_index_;
      edge.target_index_ = loop.target_index_;
      edge.transform_ = loop.transform_;
      edge.loop_edge_ = true;
      session.graph_edges_.push_back(edge);
    }
  }
  return session;
}

void SessionIo::save(const SessionData& _session, const std::filesystem::path& _directory) const {
  const auto scan_directory = _directory / "scans";
  std::filesystem::create_directories(_directory);

  writePoses(_session.frames_, _directory / "poses.txt");
  writeLoopClosures(_session.loop_closures_, _directory / "loop_closures.csv");

  std::ofstream scan_references(_directory / "scan_references.csv");
  scan_references << "index,timestamp,schema,path\n";
  for (const Frame& frame : _session.frames_) {
    std::filesystem::path saved_scan_path;
    if (frame.scan_ && !frame.scan_->empty()) {
      std::filesystem::create_directories(scan_directory);
      saved_scan_path = scan_directory / scanFilename(frame.index_, 6, ".pcd");
      if (pcl::io::savePCDFileBinaryCompressed(saved_scan_path.string(), *frame.scan_) != 0) {
        throw std::runtime_error("Failed to save scan: " + saved_scan_path.string());
      }
    }
    std::filesystem::path reference_path;
    if (!saved_scan_path.empty()) {
      reference_path = std::filesystem::relative(saved_scan_path, _directory);
    } else if (!frame.scan_path_.empty()) {
      reference_path = frame.scan_path_.is_absolute()
                           ? frame.scan_path_.lexically_normal()
                           : std::filesystem::absolute(frame.scan_path_).lexically_normal();
    }
    if (!reference_path.empty()) {
      const std::string schema = saved_scan_path.empty() ? frame.scan_schema_ : "pcd";
      scan_references << frame.index_ << ',' << std::fixed << std::setprecision(9)
                      << frame.pose_.timestamp_ << ',' << schema << ',' << reference_path.string()
                      << '\n';
    }
  }
  if (_session.global_map_ && !_session.global_map_->empty()) {
    pcl::io::savePCDFileBinaryCompressed((_directory / "global_map.pcd").string(),
                                         *_session.global_map_);
  }

  std::ofstream metadata(_directory / "metadata.yaml");
  metadata << "format_version: 1\n"
           << "name: " << _session.name_ << '\n'
           << "frame_id: " << _session.frame_id_ << '\n'
           << "pose_format: tum\n"
           << "scan_format: none\n"
           << "scan_storage: references\n"
           << "scan_extension: .pcd\n"
           << "scan_index_width: 6\n"
           << "frame_count: " << _session.frames_.size() << '\n';
}

PointCloudPtr SessionIo::loadFrameScan(const Frame& _frame) const {
  if (_frame.scan_ && !_frame.scan_->empty()) {
    return _frame.scan_;
  }
  if (_frame.scan_path_.empty()) {
    throw std::runtime_error("Frame has no scan reference");
  }
  if (_frame.scan_schema_ == "pcd") {
    return loadScan(_frame.scan_path_, ScanFormat::kPcd);
  }
  if (_frame.scan_schema_ == "bin_xyz") {
    return loadScan(_frame.scan_path_, ScanFormat::kBinXyz);
  }
  if (_frame.scan_schema_ == "bin_xyzi") {
    return loadScan(_frame.scan_path_, ScanFormat::kBinXyzi);
  }

  std::size_t stride = 0;
  if (_frame.scan_schema_ == "mulran_ouster" || _frame.scan_schema_ == "semantic_kitti_velodyne") {
    stride = 16;
  } else if (_frame.scan_schema_ == "helipr_ouster") {
    stride = 26;
  } else if (_frame.scan_schema_ == "helipr_velodyne") {
    stride = 22;
  } else if (_frame.scan_schema_ == "helipr_livox_avia") {
    stride = 19;
  } else if (_frame.scan_schema_ == "helipr_aeva") {
    constexpr std::int64_t kAevaLayoutChangeNs = 1691936557946849179LL;
    const auto timestamp_ns = static_cast<std::int64_t>(_frame.pose_.timestamp_ * 1e9);
    stride = timestamp_ns > kAevaLayoutChangeNs ? 29 : 25;
  } else {
    throw std::runtime_error("Unsupported scan schema: " + _frame.scan_schema_);
  }

  std::ifstream stream(_frame.scan_path_, std::ios::binary | std::ios::ate);
  if (!stream) {
    throw std::runtime_error("Failed to open scan: " + _frame.scan_path_.string());
  }
  const std::streamsize byte_count = stream.tellg();
  if (byte_count < 0 || static_cast<std::size_t>(byte_count) % stride != 0) {
    throw std::runtime_error("Invalid scan size: " + _frame.scan_path_.string());
  }
  stream.seekg(0);
  std::vector<char> bytes(static_cast<std::size_t>(byte_count));
  stream.read(bytes.data(), byte_count);
  PointCloudPtr cloud(new PointCloud);
  cloud->reserve(bytes.size() / stride);
  for (std::size_t offset = 0; offset < bytes.size(); offset += stride) {
    float xyz[3] = {};
    std::memcpy(xyz, bytes.data() + offset, sizeof(xyz));
    cloud->emplace_back(xyz[0], xyz[1], xyz[2]);
  }
  cloud->width = static_cast<std::uint32_t>(cloud->size());
  cloud->height = 1;
  return cloud;
}

std::vector<Pose> SessionIo::loadTumPoses(const std::filesystem::path& _path) const {
  std::ifstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to open pose file: " + _path.string());
  }

  std::vector<Pose> poses;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(stream, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') {
      continue;
    }
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    Pose pose;
    std::istringstream values(line);
    values >> pose.timestamp_ >> x >> y >> z >> qx >> qy >> qz >> qw;
    if (!values) {
      throw std::runtime_error("Invalid TUM pose at line " + std::to_string(line_number));
    }
    pose.timestamp_ = timestampSeconds(pose.timestamp_);
    Eigen::Quaterniond quaternion(qw, qx, qy, qz);
    pose.transform_.block<3, 3>(0, 0) =
        quaternionRotation(quaternion, _path.string() + ":" + std::to_string(line_number));
    pose.transform_.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
    poses.push_back(pose);
  }
  return poses;
}

std::vector<Pose> SessionIo::loadXyzQuaternionWxyzPoses(
    const std::filesystem::path& _path, const std::filesystem::path& _timestamp_path) const {
  std::ifstream stream(_path);
  if (!stream) {
    throw std::runtime_error("Failed to open pose file: " + _path.string());
  }

  std::vector<double> timestamps;
  if (!_timestamp_path.empty()) {
    for (const Pose& pose : loadTumPoses(_timestamp_path)) {
      timestamps.push_back(pose.timestamp_);
    }
  }

  std::vector<Pose> poses;
  std::string line;
  while (std::getline(stream, line)) {
    if (line.empty() || line.front() == '#') {
      continue;
    }
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double qw = 1.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    std::istringstream values(line);
    values >> x >> y >> z >> qw >> qx >> qy >> qz;
    if (!values) {
      throw std::runtime_error("Invalid XYZ/WXYZ pose at index " + std::to_string(poses.size()));
    }
    Pose pose;
    pose.timestamp_ = poses.size() < timestamps.size() ? timestamps[poses.size()] : poses.size();
    Eigen::Quaterniond quaternion(qw, qx, qy, qz);
    pose.transform_.block<3, 3>(0, 0) =
        quaternionRotation(quaternion, _path.string() + ":" + std::to_string(poses.size() + 1));
    pose.transform_.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
    poses.push_back(pose);
  }
  return poses;
}

PointCloudPtr SessionIo::loadScan(const std::filesystem::path& _path, ScanFormat _format) const {
  PointCloudPtr cloud(new PointCloud);
  if (_format == ScanFormat::kPcd) {
    if (pcl::io::loadPCDFile(_path.string(), *cloud) != 0) {
      throw std::runtime_error("Failed to load PCD scan: " + _path.string());
    }
    return cloud;
  }

  const std::size_t fields = _format == ScanFormat::kBinXyzi ? 4 : 3;
  std::ifstream stream(_path, std::ios::binary | std::ios::ate);
  if (!stream) {
    throw std::runtime_error("Failed to load BIN scan: " + _path.string());
  }
  const std::streamsize byte_count = stream.tellg();
  const std::size_t stride = fields * sizeof(float);
  if (byte_count < 0 || static_cast<std::size_t>(byte_count) % stride != 0) {
    throw std::runtime_error("Invalid BIN scan size: " + _path.string());
  }
  stream.seekg(0);
  std::vector<float> values(static_cast<std::size_t>(byte_count) / sizeof(float));
  stream.read(reinterpret_cast<char*>(values.data()), byte_count);
  cloud->reserve(values.size() / fields);
  for (std::size_t index = 0; index < values.size(); index += fields) {
    cloud->emplace_back(values[index], values[index + 1], values[index + 2]);
  }
  cloud->width = static_cast<std::uint32_t>(cloud->size());
  cloud->height = 1;
  return cloud;
}

std::string SessionIo::scanFilename(std::size_t _index, int _width,
                                    const std::string& _extension) const {
  std::ostringstream name;
  name << std::setfill('0') << std::setw(_width) << _index << _extension;
  return name.str();
}

SessionData loadSession(const SessionInput& _input) {
  if (_input.input_type_ == "converted_dataset") {
    return ConvertedDataset().load(_input);
  }
  if (_input.input_type_ == "result") {
    SessionData session = SessionIo().loadResult(_input.result_directory_);
    session.name_ = _input.name_;
    return session;
  }
  if (_input.input_type_ == "legacy") {
    return SessionIo().load(_input);
  }
  throw std::invalid_argument("Unsupported input_type: " + _input.input_type_);
}

}  // namespace multi_mapcher
