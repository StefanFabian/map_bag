//
// Created by Stefan Fabian on 10.04.26.
//

#ifndef MAP_BAG_INTEGRATORS_NOISE_MODEL_HPP
#define MAP_BAG_INTEGRATORS_NOISE_MODEL_HPP

#include <Eigen/Core>
#include <cmath>
#include <memory>

namespace map_bag::integrators
{

//! Diagonal-only first-order projection of pose covariance onto the vertical axis.
//! Uses only the diagonal entries (sigma_tz^2, sigma_roll^2, sigma_pitch^2) and
//! ignores all cross-covariances. Off-diagonal pose correlations are dropped.
//! sigma_pose_z^2 ~= sigma_tz^2 + d_h^2 * (sigma_roll^2 + sigma_pitch^2)
//! @param horizontal_distance d_h in meters.
//! @param pose_covariance 6x6 covariance matrix [tx, ty, tz, roll, pitch, yaw].
inline float computePoseVarianceDiagonal( float horizontal_distance,
                                          const Eigen::Matrix<double, 6, 6> &pose_covariance )
{
  const double sigma_tz_sq = pose_covariance( 2, 2 );
  const double sigma_roll_sq = pose_covariance( 3, 3 );
  const double sigma_pitch_sq = pose_covariance( 4, 4 );
  const double d_h_sq = static_cast<double>( horizontal_distance ) * horizontal_distance;
  return static_cast<float>( sigma_tz_sq + d_h_sq * ( sigma_roll_sq + sigma_pitch_sq ) );
}

//! Checks whether a pose covariance matrix contains valid (non-zero) vertical data.
inline bool hasPoseCovarianceVertical( const Eigen::Matrix<double, 6, 6> &cov )
{
  return cov( 2, 2 ) > 0 || cov( 3, 3 ) > 0 || cov( 4, 4 ) > 0;
}

//! Checks whether a pose covariance matrix contains valid (non-zero) horizontal data.
inline bool hasPoseCovarianceHorizontal( const Eigen::Matrix<double, 6, 6> &cov )
{
  return cov( 0, 0 ) > 0 || cov( 1, 1 ) > 0 || cov( 5, 5 ) > 0;
}

//! Fallback parameters for pose variance when no covariance is available.
//! sigma_pose_fallback^2 = sigma_0_sq + k1 * r^2
struct PoseFallbackParams {
  float sigma_0_sq = 0.01f; //!< Base position variance (m^2)
  float k1 = 0.001f;        //!< Range-dependent coefficient (m^2/m^2)
};

//! Combined result of vertical variance and horizontal covariance computation.
struct MeasurementCovariance {
  float vertical_variance;               //!< sigma_z^2 (m^2)
  Eigen::Matrix2f horizontal_covariance; //!< 2x2 covariance in world xy-plane (m^2)
};

//! Abstract sensor noise model interface.
//!
//! Defines the world-frame point-coordinate covariance produced by a single range
//! measurement. The vertical-only path is the hot path for the wavefront integrator
//! and avoids the cost of forming the 2x2 horizontal block.
//!
//! Sensor rotation is the orientation of the sensor in world frame (columns are the
//! sensor axes expressed in world coordinates). LIDAR models ignore it; depth-camera
//! models use it to rotate the intrinsically anisotropic camera-frame covariance.
struct SensorNoiseModel {
  virtual ~SensorNoiseModel() = default;

  //! Fast path: world-frame z variance of a single point measurement.
  virtual float computeVerticalVariance( const Eigen::Vector3f &sensor_pos,
                                         const Eigen::Matrix3f &sensor_rotation,
                                         const Eigen::Vector3f &point,
                                         const Eigen::Matrix<double, 6, 6> &pose_covariance,
                                         float resolution ) const = 0;

  //! 2x2 covariance of a single point measurement projected onto the world xy-plane.
  virtual Eigen::Matrix2f
  computeHorizontalCovariance( const Eigen::Vector3f &sensor_pos,
                               const Eigen::Matrix3f &sensor_rotation, const Eigen::Vector3f &point,
                               const Eigen::Matrix<double, 6, 6> &pose_covariance ) const = 0;

  //! Full covariance: both vertical variance and horizontal covariance.
  virtual MeasurementCovariance
  computeFullCovariance( const Eigen::Vector3f &sensor_pos, const Eigen::Matrix3f &sensor_rotation,
                         const Eigen::Vector3f &point,
                         const Eigen::Matrix<double, 6, 6> &pose_covariance,
                         float resolution ) const = 0;
};

} // namespace map_bag::integrators

#endif // MAP_BAG_INTEGRATORS_NOISE_MODEL_HPP
