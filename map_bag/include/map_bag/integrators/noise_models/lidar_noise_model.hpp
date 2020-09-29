//
// Created by Stefan Fabian on 14.04.26.
//

#ifndef MAP_BAG_INTEGRATORS_NOISE_MODELS_LIDAR_NOISE_MODEL_HPP
#define MAP_BAG_INTEGRATORS_NOISE_MODELS_LIDAR_NOISE_MODEL_HPP

#include <map_bag/integrators/noise_model.hpp>

namespace map_bag::integrators
{

//! Noise model for LIDAR sensors.
//! sigma_range^2 = base_variance + range_coefficient * r^2
//! Angular noise is treated as isotropic in the plane perpendicular to the beam.
//! Vertical sensor contribution to z is u_z^2 * sigma_range^2 + range^2 * cos_el^2 * sigma_a^2,
//! where u_z is the beam direction's z component and elevation is the angle to the xy-plane.
//! Horizontal radial sensor contribution is cos_el^2 * sigma_range^2 + range^2 * u_z^2 * sigma_a^2;
//! horizontal tangential is range^2 * sigma_a^2.
//! LIDAR is spherically symmetric around the beam, so sensor rotation is ignored.
struct LidarNoiseModel : SensorNoiseModel {
  float base_variance = 0.001f;      //!< Variance at zero range (m^2)
  float range_coefficient = 0.0001f; //!< Range-dependent variance growth (m^2/m^2)
  float angular_noise = 0.002f;      //!< Beam angular noise standard deviation (rad)
  PoseFallbackParams pose_fallback;  //!< Used when pose_covariance is zero

private:
  struct PrecomputedTerms {
    Eigen::Vector3f ray;
    float range_sq;
    Eigen::Vector2f beam_dir;
    float range_h_sq;
    float range_h;
    float u_z_sq;
    float cos_el_sq;
    float sigma_range_sq;
  };

  PrecomputedTerms precomputeTerms( const Eigen::Vector3f &sensor_pos,
                                    const Eigen::Vector3f &point ) const
  {
    PrecomputedTerms terms;
    terms.ray = point - sensor_pos;
    terms.range_sq = terms.ray.squaredNorm();
    terms.range_h_sq = terms.ray.head<2>().squaredNorm();
    terms.range_h = std::sqrt( terms.range_h_sq );
    terms.u_z_sq = terms.range_sq > 0 ? ( terms.ray.z() * terms.ray.z() ) / terms.range_sq : 0.0f;
    terms.cos_el_sq = terms.range_sq > 0 ? terms.range_h_sq / terms.range_sq : 1.0f;
    terms.sigma_range_sq = base_variance + range_coefficient * terms.range_sq;

    if ( terms.range_h > 1e-6f ) {
      terms.beam_dir = terms.ray.head<2>() / terms.range_h;
    } else {
      terms.beam_dir = Eigen::Vector2f::UnitX();
    }
    return terms;
  }

  float computeVerticalVarianceFromTerms( const PrecomputedTerms &terms,
                                          const Eigen::Matrix<double, 6, 6> &pose_covariance,
                                          float resolution ) const
  {
    // Project range noise onto z, plus elevation-angle jitter contribution.
    const float sigma_sensor_z_sq = terms.u_z_sq * terms.sigma_range_sq +
                                    terms.range_sq * terms.cos_el_sq * angular_noise * angular_noise;

    float sigma_pose_z_sq;
    if ( hasPoseCovarianceVertical( pose_covariance ) ) {
      sigma_pose_z_sq = computePoseVarianceDiagonal( terms.range_h, pose_covariance );
    } else {
      sigma_pose_z_sq = pose_fallback.sigma_0_sq + pose_fallback.k1 * terms.range_sq;
    }

    // Cell discretization (worst case, no normal known).
    const float sigma_disc_sq = resolution * resolution / 12.0f;

    return sigma_sensor_z_sq + sigma_pose_z_sq + sigma_disc_sq;
  }

  Eigen::Matrix2f
  computeHorizontalCovarianceFromTerms( const PrecomputedTerms &terms,
                                        const Eigen::Matrix<double, 6, 6> &pose_covariance ) const
  {
    // r_h = r*cos(el): ∂r_h/∂r = cos(el), ∂r_h/∂el = -r*sin(el).
    // Elevation jitter sweeps the beam radially in xy by r*sin(el), squared = range_sq*u_z_sq.
    const float angular_var = angular_noise * angular_noise;
    const float sigma_radial_sq =
        terms.sigma_range_sq * terms.cos_el_sq + terms.range_sq * terms.u_z_sq * angular_var;
    const float sigma_tangential_sq = angular_var * terms.range_sq;

    const float bx = terms.beam_dir.x(), by = terms.beam_dir.y();
    const float diff = sigma_radial_sq - sigma_tangential_sq;
    Eigen::Matrix2f C;
    C( 0, 0 ) = bx * bx * sigma_radial_sq + by * by * sigma_tangential_sq;
    C( 1, 1 ) = by * by * sigma_radial_sq + bx * bx * sigma_tangential_sq;
    C( 0, 1 ) = C( 1, 0 ) = bx * by * diff;

    if ( hasPoseCovarianceHorizontal( pose_covariance ) ) {
      C( 0, 0 ) += static_cast<float>( pose_covariance( 0, 0 ) );
      C( 1, 1 ) += static_cast<float>( pose_covariance( 1, 1 ) );
      C( 0, 1 ) += static_cast<float>( pose_covariance( 0, 1 ) );
      C( 1, 0 ) = C( 0, 1 );
      // Yaw rotates the horizontal point offset; magnitude scales with horizontal distance, not 3D range.
      const float sigma_yaw_sq = static_cast<float>( pose_covariance( 5, 5 ) );
      const float yaw_term = terms.range_h_sq * sigma_yaw_sq;
      C( 0, 0 ) += by * by * yaw_term;
      C( 1, 1 ) += bx * bx * yaw_term;
      C( 0, 1 ) -= bx * by * yaw_term;
      C( 1, 0 ) = C( 0, 1 );
    } else {
      const float sigma_h_sq = pose_fallback.sigma_0_sq + pose_fallback.k1 * terms.range_sq;
      C( 0, 0 ) += sigma_h_sq;
      C( 1, 1 ) += sigma_h_sq;
    }
    return C;
  }

public:
  float computeVerticalVariance( const Eigen::Vector3f &sensor_pos,
                                 const Eigen::Matrix3f & /*sensor_rotation*/,
                                 const Eigen::Vector3f &point,
                                 const Eigen::Matrix<double, 6, 6> &pose_covariance,
                                 float resolution ) const override
  {
    const PrecomputedTerms terms = precomputeTerms( sensor_pos, point );
    return computeVerticalVarianceFromTerms( terms, pose_covariance, resolution );
  }

  Eigen::Matrix2f
  computeHorizontalCovariance( const Eigen::Vector3f &sensor_pos,
                               const Eigen::Matrix3f & /*sensor_rotation*/,
                               const Eigen::Vector3f &point,
                               const Eigen::Matrix<double, 6, 6> &pose_covariance ) const override
  {
    const PrecomputedTerms terms = precomputeTerms( sensor_pos, point );
    return computeHorizontalCovarianceFromTerms( terms, pose_covariance );
  }

  MeasurementCovariance computeFullCovariance( const Eigen::Vector3f &sensor_pos,
                                               const Eigen::Matrix3f &sensor_rotation,
                                               const Eigen::Vector3f &point,
                                               const Eigen::Matrix<double, 6, 6> &pose_covariance,
                                               float resolution ) const override
  {
    const PrecomputedTerms terms = precomputeTerms( sensor_pos, point );
    return { computeVerticalVarianceFromTerms( terms, pose_covariance, resolution ),
             computeHorizontalCovarianceFromTerms( terms, pose_covariance ) };
  }
};

} // namespace map_bag::integrators

#endif // MAP_BAG_INTEGRATORS_NOISE_MODELS_LIDAR_NOISE_MODEL_HPP
