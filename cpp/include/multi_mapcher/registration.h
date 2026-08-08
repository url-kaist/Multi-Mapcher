#pragma once

#include <Eigen/Core>

#include "multi_mapcher/data_types.h"

namespace multi_mapcher {

struct RegistrationResult {
  Eigen::Matrix4d transform_ = Eigen::Matrix4d::Identity();
  double score_ = 0.0;
  bool converged_ = false;
  bool score_valid_ = false;
};

class Registration {
 public:
  /**
   * @brief Runs KISS-Matcher followed by ICP or GICP refinement.
   * @param _source Source point cloud.
   * @param _target Target point cloud.
   * @param _parameters Registration parameters.
   * @param _inputs_are_downsampled True when both inputs already use the configured voxel size.
   * @return Estimated source-to-target transformation and score.
   */
  RegistrationResult align(const PointCloudPtr& _source, const PointCloudPtr& _target,
                           const RegistrationParameters& _parameters,
                           bool _inputs_are_downsampled = false) const;

  /**
   * @brief Refines a provided source-to-target transformation with ICP or GICP.
   * @param _source Source point cloud.
   * @param _target Target point cloud.
   * @param _initial_transform Initial source-to-target transformation.
   * @param _parameters Shared registration parameters.
   * @return Refined source-to-target transformation and score.
   */
  RegistrationResult alignFromInitial(const PointCloudPtr& _source, const PointCloudPtr& _target,
                                      const Eigen::Matrix4d& _initial_transform,
                                      const RegistrationParameters& _parameters) const;

 private:
  /**
   * @brief Downsamples a point cloud.
   * @param _cloud Input point cloud.
   * @param _voxel_size Voxel leaf size.
   * @return Downsampled point cloud.
   */
  PointCloudPtr downsample(const PointCloudPtr& _cloud, double _voxel_size) const;
};

}  // namespace multi_mapcher
