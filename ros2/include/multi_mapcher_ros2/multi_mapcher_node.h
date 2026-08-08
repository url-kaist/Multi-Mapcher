#pragma once

#include <pcl_conversions/pcl_conversions.h>

#include <filesystem>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <vector>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/isae_evaluator.h"
#include "multi_mapcher/pgo.h"
#include "multi_mapcher/result_io.h"
#include "multi_mapcher/session_io.h"

namespace multi_mapcher_ros2 {

class MultiMapcherNode : public rclcpp::Node {
 public:
  /**
   * @brief Creates the ROS 2 runner and declares its file parameters.
   * @param _options ROS 2 node options and parameter overrides.
   * @return Constructed node.
   */
  explicit MultiMapcherNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

  /**
   * @brief Runs the configured pipeline and publishes transient-local results.
   * @return Nothing.
   */
  void run();

 private:
  void runSingle(const multi_mapcher::DatasetConfig& _dataset,
                 const multi_mapcher::PgoParameters& _parameters);
  void runMulti(const multi_mapcher::DatasetConfig& _dataset,
                const multi_mapcher::PgoParameters& _parameters);
  void publishSession(const multi_mapcher::SessionData& _before,
                      const multi_mapcher::SessionData& _after, const std::string& _topic_prefix);
  void publishCloud(const multi_mapcher::PointCloudPtr& _cloud, const std::string& _frame_id,
                    const std::string& _topic);
  void publishPath(const multi_mapcher::SessionData& _session, const std::string& _topic);
  multi_mapcher::PointCloudPtr mergeMaps(
      const std::vector<multi_mapcher::SessionData>& _sessions) const;

  std::filesystem::path dataset_path_;
  std::filesystem::path parameters_path_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> cloud_publishers_;
  std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr> path_publishers_;
};

}  // namespace multi_mapcher_ros2
