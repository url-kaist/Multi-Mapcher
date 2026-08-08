#include "multi_mapcher/registration.h"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>

#include <kiss_matcher/KISSMatcher.hpp>
#include <stdexcept>
#include <vector>

namespace multi_mapcher {
namespace {

std::vector<Eigen::Vector3f> toEigenPoints(const PointCloud& _cloud) {
  std::vector<Eigen::Vector3f> points;
  points.reserve(_cloud.size());
  for (const pcl::PointXYZ& point : _cloud) {
    points.emplace_back(point.x, point.y, point.z);
  }
  return points;
}

}  // namespace

RegistrationResult Registration::align(const PointCloudPtr& _source, const PointCloudPtr& _target,
                                       const RegistrationParameters& _parameters,
                                       bool _inputs_are_downsampled) const {
  if (!_source || !_target || _source->empty() || _target->empty()) {
    throw std::invalid_argument("Registration requires two non-empty point clouds");
  }

  const PointCloudPtr source =
      _inputs_are_downsampled ? _source : downsample(_source, _parameters.voxel_size_);
  const PointCloudPtr target =
      _inputs_are_downsampled ? _target : downsample(_target, _parameters.voxel_size_);

  kiss_matcher::KISSMatcherConfig matcher_config(
      static_cast<float>(_parameters.voxel_size_), false, _parameters.use_quatro_, 1.0F,
      _parameters.maximum_correspondences_, static_cast<float>(_parameters.normal_radius_gain_),
      static_cast<float>(_parameters.fpfh_radius_gain_),
      static_cast<float>(_parameters.robin_noise_bound_gain_),
      static_cast<float>(_parameters.solver_noise_bound_gain_), false);
  kiss_matcher::KISSMatcher matcher(matcher_config);
  const auto solution = matcher.estimate(toEigenPoints(*source), toEigenPoints(*target));

  RegistrationResult result;
  if (!solution.valid) {
    return result;
  }
  result.transform_.block<3, 3>(0, 0) = solution.rotation;
  result.transform_.block<3, 1>(0, 3) = solution.translation;
  if (_parameters.refinement_method_ == "none") {
    result.converged_ = true;
    return result;
  }

  RegistrationParameters refinement_parameters = _parameters;
  refinement_parameters.voxel_size_ = 0.0;
  return alignFromInitial(source, target, result.transform_, refinement_parameters);
}

RegistrationResult Registration::alignFromInitial(const PointCloudPtr& _source,
                                                  const PointCloudPtr& _target,
                                                  const Eigen::Matrix4d& _initial_transform,
                                                  const RegistrationParameters& _parameters) const {
  if (!_source || !_target || _source->empty() || _target->empty()) {
    throw std::invalid_argument("Registration requires two non-empty point clouds");
  }
  const PointCloudPtr source = downsample(_source, _parameters.voxel_size_);
  const PointCloudPtr target = downsample(_target, _parameters.voxel_size_);
  PointCloudPtr initial_source(new PointCloud);
  pcl::transformPointCloud(*source, *initial_source, _initial_transform.cast<float>());
  PointCloud aligned;
  RegistrationResult result;
  result.transform_ = _initial_transform;

  if (_parameters.refinement_method_ == "none") {
    result.converged_ = true;
    return result;
  }

  constexpr std::size_t minimum_icp_points = 3;
  if (initial_source->size() < minimum_icp_points || target->size() < minimum_icp_points) {
    return result;
  }

  if (_parameters.refinement_method_ == "icp") {
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> refinement;
    refinement.setInputSource(initial_source);
    refinement.setInputTarget(target);
    refinement.setMaxCorrespondenceDistance(_parameters.max_correspondence_distance_);
    refinement.setMaximumIterations(_parameters.maximum_iterations_);
    refinement.align(aligned);
    result.transform_ = refinement.getFinalTransformation().cast<double>() * result.transform_;
    result.score_ = _parameters.fitness_score_distance_ > 0.0
                        ? refinement.getFitnessScore(_parameters.fitness_score_distance_)
                        : refinement.getFitnessScore();
    result.converged_ = refinement.hasConverged();
    result.score_valid_ = true;
    return result;
  }

  if (_parameters.refinement_method_ == "gicp") {
    // PCL GICP estimates each covariance from 20 neighbors by default and may
    // dereference invalid neighborhoods instead of returning a clean failure.
    constexpr std::size_t minimum_gicp_points = 20;
    if (initial_source->size() < minimum_gicp_points || target->size() < minimum_gicp_points) {
      return result;
    }
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> refinement;
    refinement.setInputSource(initial_source);
    refinement.setInputTarget(target);
    refinement.setMaxCorrespondenceDistance(_parameters.max_correspondence_distance_);
    refinement.setMaximumIterations(_parameters.maximum_iterations_);
    refinement.align(aligned);
    result.transform_ = refinement.getFinalTransformation().cast<double>() * result.transform_;
    result.score_ = _parameters.fitness_score_distance_ > 0.0
                        ? refinement.getFitnessScore(_parameters.fitness_score_distance_)
                        : refinement.getFitnessScore();
    result.converged_ = refinement.hasConverged();
    result.score_valid_ = true;
    return result;
  }

  throw std::invalid_argument("refinement_method must be none, icp, or gicp");
}

PointCloudPtr Registration::downsample(const PointCloudPtr& _cloud, double _voxel_size) const {
  if (_voxel_size <= 0.0) {
    return PointCloudPtr(new PointCloud(*_cloud));
  }
  PointCloudPtr filtered(new PointCloud);
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(_cloud);
  const float leaf_size = static_cast<float>(_voxel_size);
  filter.setLeafSize(leaf_size, leaf_size, leaf_size);
  filter.filter(*filtered);
  return filtered;
}

}  // namespace multi_mapcher
