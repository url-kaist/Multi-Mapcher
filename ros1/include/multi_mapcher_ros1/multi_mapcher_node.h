#pragma once

#include <nav_msgs/Path.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <Eigen/Geometry>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "multi_mapcher/configuration.h"
#include "multi_mapcher/isae_evaluator.h"
#include "multi_mapcher/pgo.h"
#include "multi_mapcher/result_io.h"
#include "multi_mapcher/session_io.h"

namespace multi_mapcher_ros1 {

class MultiMapcherNode {
 public:
  /**
   * @brief Creates the ROS 1 runner and reads private parameters.
   * @param _node_handle Global node handle.
   * @param _private_node_handle Private node handle.
   * @return Constructed node.
   */
  MultiMapcherNode(const ros::NodeHandle& _node_handle,
                   const ros::NodeHandle& _private_node_handle);

  /**
   * @brief Runs the configured pipeline and publishes latched comparison topics.
   * @return Nothing.
   */
  void run();

 private:
  /**
   * @brief Runs and publishes single-session results.
   * @param _dataset Dataset configuration.
   * @param _parameters Shared PGO parameters.
   * @return Nothing.
   */
  void runSingle(const multi_mapcher::DatasetConfig& _dataset,
                 const multi_mapcher::PgoParameters& _parameters);

  /**
   * @brief Runs and publishes multi-session results.
   * @param _dataset Dataset configuration.
   * @param _parameters Shared PGO parameters.
   * @return Nothing.
   */
  void runMulti(const multi_mapcher::DatasetConfig& _dataset,
                const multi_mapcher::PgoParameters& _parameters);

  /**
   * @brief Publishes one before-and-after session pair.
   * @param _before Session before optimization.
   * @param _after Session after optimization.
   * @param _topic_prefix Topic prefix.
   * @return Nothing.
   */
  void publishSession(const multi_mapcher::SessionData& _before,
                      const multi_mapcher::SessionData& _after, const std::string& _topic_prefix);

  /**
   * @brief Publishes a point cloud as a latched topic.
   * @param _cloud Point cloud.
   * @param _frame_id ROS frame ID.
   * @param _topic Topic name.
   * @return Nothing.
   */
  void publishCloud(const multi_mapcher::PointCloudPtr& _cloud, const std::string& _frame_id,
                    const std::string& _topic);

  /**
   * @brief Publishes a trajectory as a latched path.
   * @param _session Session containing poses.
   * @param _topic Topic name.
   * @return Nothing.
   */
  void publishPath(const multi_mapcher::SessionData& _session, const std::string& _topic);

  /**
   * @brief Merges session maps without modifying them.
   * @param _sessions Sessions to merge.
   * @return Merged point cloud.
   */
  multi_mapcher::PointCloudPtr mergeMaps(
      const std::vector<multi_mapcher::SessionData>& _sessions) const;

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::filesystem::path dataset_path_;
  std::filesystem::path parameters_path_;
  std::vector<ros::Publisher> publishers_;
};

}  // namespace multi_mapcher_ros1
