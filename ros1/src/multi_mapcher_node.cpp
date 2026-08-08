#include "multi_mapcher_ros1/multi_mapcher_node.h"

#include <utility>

namespace multi_mapcher_ros1 {
namespace {

std::size_t graphLoopCount(const multi_mapcher::SessionData& _session) {
  std::size_t count = 0;
  for (const multi_mapcher::GraphEdge& edge : _session.graph_edges_) {
    count += edge.loop_edge_ ? 1 : 0;
  }
  return count;
}

}  // namespace

MultiMapcherNode::MultiMapcherNode(const ros::NodeHandle& _node_handle,
                                   const ros::NodeHandle& _private_node_handle)
    : node_handle_(_node_handle), private_node_handle_(_private_node_handle) {
  std::string dataset_path;
  std::string parameters_path;
  if (!private_node_handle_.getParam("dataset_yaml", dataset_path) ||
      !private_node_handle_.getParam("parameters_yaml", parameters_path)) {
    throw std::invalid_argument("dataset_yaml and parameters_yaml are required");
  }
  dataset_path_ = dataset_path;
  parameters_path_ = parameters_path;
}

void MultiMapcherNode::run() {
  const multi_mapcher::DatasetConfig dataset = multi_mapcher::loadDatasetConfig(dataset_path_);
  const multi_mapcher::PgoParameters parameters =
      multi_mapcher::loadPgoParameters(parameters_path_);
  if (dataset.mode_ == "single_session") {
    runSingle(dataset, parameters);
  } else if (dataset.mode_ == "multi_session") {
    runMulti(dataset, parameters);
  } else {
    throw std::invalid_argument("mode must be single_session or multi_session");
  }
}

void MultiMapcherNode::runSingle(const multi_mapcher::DatasetConfig& _dataset,
                                 const multi_mapcher::PgoParameters& _parameters) {
  const multi_mapcher::ResultIo result_io;
  result_io.saveConfiguration(dataset_path_, parameters_path_, _dataset.output_directory_);
  for (const multi_mapcher::SessionInput& input : _dataset.sessions_) {
    ROS_INFO_STREAM("Running single-session PGO: " << input.name_);
    const multi_mapcher::SingleSessionResult result =
        multi_mapcher::SingleSessionPgo().run(multi_mapcher::loadSession(input), _parameters);
    result_io.saveSingleSession(result, _dataset.output_directory_ / input.name_);
    publishSession(result.before_, result.after_, input.name_);
  }
}

void MultiMapcherNode::runMulti(const multi_mapcher::DatasetConfig& _dataset,
                                const multi_mapcher::PgoParameters& _parameters) {
  std::vector<multi_mapcher::SessionData> sessions;
  sessions.reserve(_dataset.sessions_.size());
  for (const multi_mapcher::SessionInput& input : _dataset.sessions_) {
    ROS_INFO_STREAM("Loading session: " << input.name_);
    multi_mapcher::SessionData session = multi_mapcher::loadSession(input);
    const std::size_t loop_count = graphLoopCount(session);
    ROS_INFO_STREAM("Session " << input.name_ << ": " << session.frames_.size() << " poses, "
                               << loop_count << " graph loop edges");
    if (loop_count == 0) {
      ROS_WARN_STREAM("Session '" << input.name_
                                  << "' has no intra-session loop constraint; multi-session "
                                     "optimization may deform or collapse its pose graph");
    }
    sessions.push_back(std::move(session));
  }
  const multi_mapcher::MultiSessionResult result =
      multi_mapcher::MultiSessionPgo().run(sessions, _parameters);
  const multi_mapcher::ResultIo result_io;
  result_io.saveConfiguration(dataset_path_, parameters_path_, _dataset.output_directory_);
  result_io.saveMultiSession(result, _dataset.output_directory_);
  if (_dataset.isae_.enabled_) {
    const multi_mapcher::IsaeEvaluator evaluator;
    const multi_mapcher::IsaeResult isae = evaluator.evaluate(result, _dataset);
    evaluator.save(isae, _dataset.output_directory_ / "isae.txt");
    ROS_INFO_STREAM("iSAE after: " << isae.after_.translation_error_m_ << " m / "
                                   << isae.after_.rotation_error_deg_ << " deg");
  }

  for (std::size_t index = 0; index < result.before_.size(); ++index) {
    publishSession(result.before_[index], result.after_[index], result.before_[index].name_);
  }
  publishCloud(mergeMaps(result.before_), result.before_.front().frame_id_,
               "multi_session/merged_before");
  publishCloud(result.merged_map_, result.after_.front().frame_id_, "multi_session/merged_after");
}

void MultiMapcherNode::publishSession(const multi_mapcher::SessionData& _before,
                                      const multi_mapcher::SessionData& _after,
                                      const std::string& _topic_prefix) {
  publishCloud(_before.global_map_, _before.frame_id_, _topic_prefix + "/map_before");
  publishCloud(_after.global_map_, _after.frame_id_, _topic_prefix + "/map_after");
  publishPath(_before, _topic_prefix + "/path_before");
  publishPath(_after, _topic_prefix + "/path_after");
}

void MultiMapcherNode::publishCloud(const multi_mapcher::PointCloudPtr& _cloud,
                                    const std::string& _frame_id, const std::string& _topic) {
  if (!_cloud || _cloud->empty()) {
    return;
  }
  sensor_msgs::PointCloud2 message;
  pcl::toROSMsg(*_cloud, message);
  message.header.frame_id = _frame_id;
  message.header.stamp = ros::Time::now();
  publishers_.push_back(node_handle_.advertise<sensor_msgs::PointCloud2>(_topic, 1, true));
  publishers_.back().publish(message);
}

void MultiMapcherNode::publishPath(const multi_mapcher::SessionData& _session,
                                   const std::string& _topic) {
  nav_msgs::Path path;
  path.header.frame_id = _session.frame_id_;
  path.header.stamp = ros::Time::now();
  path.poses.reserve(_session.frames_.size());
  for (const multi_mapcher::Frame& frame : _session.frames_) {
    geometry_msgs::PoseStamped pose;
    pose.header = path.header;
    pose.header.stamp = ros::Time(frame.pose_.timestamp_);
    pose.pose.position.x = frame.pose_.transform_(0, 3);
    pose.pose.position.y = frame.pose_.transform_(1, 3);
    pose.pose.position.z = frame.pose_.transform_(2, 3);
    const Eigen::Quaterniond quaternion(frame.pose_.transform_.block<3, 3>(0, 0));
    pose.pose.orientation.x = quaternion.x();
    pose.pose.orientation.y = quaternion.y();
    pose.pose.orientation.z = quaternion.z();
    pose.pose.orientation.w = quaternion.w();
    path.poses.push_back(pose);
  }
  publishers_.push_back(node_handle_.advertise<nav_msgs::Path>(_topic, 1, true));
  publishers_.back().publish(path);
}

multi_mapcher::PointCloudPtr MultiMapcherNode::mergeMaps(
    const std::vector<multi_mapcher::SessionData>& _sessions) const {
  multi_mapcher::PointCloudPtr merged(new multi_mapcher::PointCloud);
  for (const multi_mapcher::SessionData& session : _sessions) {
    if (session.global_map_) {
      *merged += *session.global_map_;
    }
  }
  return merged;
}

}  // namespace multi_mapcher_ros1

int main(int _argc, char** _argv) {
  ros::init(_argc, _argv, "multi_mapcher");
  try {
    const ros::NodeHandle node_handle;
    const ros::NodeHandle private_node_handle("~");
    multi_mapcher_ros1::MultiMapcherNode node(node_handle, private_node_handle);
    node.run();
    ros::spin();
    return 0;
  } catch (const std::exception& _error) {
    ROS_FATAL_STREAM(_error.what());
    return 1;
  }
}
