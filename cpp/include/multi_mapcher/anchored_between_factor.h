#pragma once

// Adapted and refactored from LT-mapper's BetweenFactorWithAnchoring:
// https://github.com/gisbi-kim/lt-mapper
// Copyright (c) 2025 Giseop Kim, licensed under the MIT License.
// See THIRD_PARTY_NOTICES.md for the complete upstream notice.

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <boost/optional.hpp>
#include <boost/shared_ptr.hpp>
#include <functional>
#include <string>

namespace multi_mapcher {

template <class Value>
class AnchoredBetweenFactor : public gtsam::NoiseModelFactor4<Value, Value, Value, Value> {
 public:
  using Base = gtsam::NoiseModelFactor4<Value, Value, Value, Value>;
  using SharedPtr = boost::shared_ptr<AnchoredBetweenFactor<Value>>;

  /**
   * @brief Creates an empty factor for serialization support.
   * @return Constructed factor.
   */
  AnchoredBetweenFactor() = default;

  /**
   * @brief Creates an inter-session factor with two session anchors.
   * @param _source_key Source frame key.
   * @param _target_key Target frame key.
   * @param _source_anchor_key Source anchor key.
   * @param _target_anchor_key Target anchor key.
   * @param _measured Measured global source-to-target relation.
   * @param _noise_model Factor noise model.
   * @return Constructed factor.
   */
  AnchoredBetweenFactor(gtsam::Key _source_key, gtsam::Key _target_key,
                        gtsam::Key _source_anchor_key, gtsam::Key _target_anchor_key,
                        const Value& _measured, const gtsam::SharedNoiseModel& _noise_model)
      : Base(_noise_model, _source_key, _target_key, _source_anchor_key, _target_anchor_key),
        measured_(_measured) {}

  /**
   * @brief Creates a deep factor copy.
   * @return Copied nonlinear factor.
   */
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return boost::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new AnchoredBetweenFactor<Value>(*this)));
  }

  /**
   * @brief Prints the factor.
   * @param _prefix Output prefix.
   * @param _key_formatter Key formatter.
   * @return Nothing.
   */
  void print(const std::string& _prefix, const gtsam::KeyFormatter& _key_formatter =
                                             gtsam::DefaultKeyFormatter) const override {
    Base::print(_prefix, _key_formatter);
    gtsam::traits<Value>::Print(measured_, "measured");
  }

  /**
   * @brief Compares two factors.
   * @param _other Other factor.
   * @param _tolerance Numeric tolerance.
   * @return True when both factors are equal.
   */
  bool equals(const gtsam::NonlinearFactor& _other, double _tolerance = 1e-9) const override {
    const auto* other = dynamic_cast<const AnchoredBetweenFactor<Value>*>(&_other);
    return other != nullptr && Base::equals(*other, _tolerance) &&
           gtsam::traits<Value>::Equals(measured_, other->measured_, _tolerance);
  }

  /**
   * @brief Evaluates the anchored between error and optional Jacobians.
   * @param _source Source local pose.
   * @param _target Target local pose.
   * @param _source_anchor Source session anchor.
   * @param _target_anchor Target session anchor.
   * @param _source_jacobian Optional source Jacobian.
   * @param _target_jacobian Optional target Jacobian.
   * @param _source_anchor_jacobian Optional source-anchor Jacobian.
   * @param _target_anchor_jacobian Optional target-anchor Jacobian.
   * @return Local-coordinate residual.
   */
  gtsam::Vector evaluateError(
      const Value& _source, const Value& _target, const Value& _source_anchor,
      const Value& _target_anchor, boost::optional<gtsam::Matrix&> _source_jacobian = boost::none,
      boost::optional<gtsam::Matrix&> _target_jacobian = boost::none,
      boost::optional<gtsam::Matrix&> _source_anchor_jacobian = boost::none,
      boost::optional<gtsam::Matrix&> _target_anchor_jacobian = boost::none) const override {
    const std::function<gtsam::Vector(const Value&, const Value&, const Value&, const Value&)>
        error_function =
            std::bind(&AnchoredBetweenFactor<Value>::unwhitenedError, this, std::placeholders::_1,
                      std::placeholders::_2, std::placeholders::_3, std::placeholders::_4);
    if (_source_jacobian) {
      *_source_jacobian = gtsam::numericalDerivative41<gtsam::Vector, Value, Value, Value, Value>(
          error_function, _source, _target, _source_anchor, _target_anchor);
    }
    if (_target_jacobian) {
      *_target_jacobian = gtsam::numericalDerivative42<gtsam::Vector, Value, Value, Value, Value>(
          error_function, _source, _target, _source_anchor, _target_anchor);
    }
    if (_source_anchor_jacobian) {
      *_source_anchor_jacobian =
          gtsam::numericalDerivative43<gtsam::Vector, Value, Value, Value, Value>(
              error_function, _source, _target, _source_anchor, _target_anchor);
    }
    if (_target_anchor_jacobian) {
      *_target_anchor_jacobian =
          gtsam::numericalDerivative44<gtsam::Vector, Value, Value, Value, Value>(
              error_function, _source, _target, _source_anchor, _target_anchor);
    }
    return unwhitenedError(_source, _target, _source_anchor, _target_anchor);
  }

 private:
  /**
   * @brief Computes the residual without Jacobians.
   * @param _source Source local pose.
   * @param _target Target local pose.
   * @param _source_anchor Source session anchor.
   * @param _target_anchor Target session anchor.
   * @return Local-coordinate residual.
   */
  gtsam::Vector unwhitenedError(const Value& _source, const Value& _target,
                                const Value& _source_anchor, const Value& _target_anchor) const {
    const Value global_source = _source_anchor.compose(_source);
    const Value global_target = _target_anchor.compose(_target);
    return gtsam::traits<Value>::Local(measured_, global_source.between(global_target));
  }

  Value measured_;
};

}  // namespace multi_mapcher
