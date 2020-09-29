//
// Created by Stefan Fabian on 15.04.26.
//

#ifndef MAP_BAG_INTEGRATORS_NOISE_MODELS_DEPTH_CAMERA_NOISE_MODEL_HPP
#define MAP_BAG_INTEGRATORS_NOISE_MODELS_DEPTH_CAMERA_NOISE_MODEL_HPP

#include <map_bag/integrators/noise_model.hpp>

namespace map_bag::integrators
{

//! Noise model for triangulation-based depth cameras.
//!
//! Covers passive stereo (e.g. ZED), active stereo with IR projector (e.g. RealSense D-series),
//! and structured-light (e.g. Kinect v1, Orbbec Astra, RealSense SR300). All recover depth from
//! disparity d: z = f*b/d, giving
//!   sigma_z = z^2 * sigma_d / (f*b)     (Matthies & Shafer 1987; Khoshelham & Elberink 2012)
//! so the axial (optical-axis) variance is quartic in depth:
//!   sigma_axial^2(z) = sigma_0_sq + (sigma_d_px / (focal_length_px * baseline_m))^2 * z^4.
//!
//! For structured-light / active-stereo cameras, baseline_m is the projector-camera baseline,
//! and disparity_sigma_px is typically smaller than passive stereo due to the clean projected
//! pattern (~0.1-0.2 px vs ~0.3-0.5 px).
//!
//! Time-of-flight cameras (Kinect v2, Azure Kinect, picoflexx) use ToFDepthCameraNoiseModel
//! instead — their phase-shift physics produce a different variance profile.
//!
//! Lateral (pixel-plane) noise scales linearly with depth:
//!   sigma_lat = angular_noise * z_cam     (angular_noise in radians per pixel)
//!
//! The covariance is diagonal in the camera frame (x=right, y=down, z=optical axis) and
//! gets rotated into world frame using the sensor orientation.
struct DepthCameraNoiseModel : SensorNoiseModel {
  // Minimum z_cam (m) used in axial/lateral variance evaluation. Points at or behind the
  // sensor are non-physical for a depth camera; clamping protects against z_cam=0
  // collapsing the whole covariance to sigma_0_sq.
  static constexpr float kMinZCam = 0.05f;

  float focal_length_px = 600.0f;   //!< Focal length in pixels
  float baseline_m = 0.05f;         //!< Stereo / projector-camera baseline in meters
  float disparity_sigma_px = 0.3f;  //!< Disparity noise standard deviation (pixels)
  float axial_sigma_0_sq = 1e-4f;   //!< Near-field axial variance floor (m^2)
  float angular_noise = 0.002f;     //!< Per-pixel angular jitter (rad)
  PoseFallbackParams pose_fallback; //!< Used when pose_covariance is zero

  //! sigma_axial^2(z_cam) = sigma_0_sq + k_quad * z_cam^4
  //! k_quad = (sigma_d / (f * b))^2
  float axialVariance( float z_cam ) const
  {
    const float fb = focal_length_px * baseline_m;
    const float k_quad = ( disparity_sigma_px * disparity_sigma_px ) / ( fb * fb );
    const float z2 = z_cam * z_cam;
    return axial_sigma_0_sq + k_quad * z2 * z2;
  }

  //! sigma_lateral^2(z_cam) = (angular_noise * z_cam)^2
  float lateralVariance( float z_cam ) const
  {
    const float s = angular_noise * z_cam;
    return s * s;
  }

private:
  struct PrecomputedTerms {
    Eigen::Vector3f ray;
    float range_h;
    float sa2;
    float sl2;
  };

  PrecomputedTerms precomputeTerms( const Eigen::Vector3f &sensor_pos, const Eigen::Matrix3f &R,
                                    const Eigen::Vector3f &point ) const
  {
    PrecomputedTerms t;
    t.ray = point - sensor_pos;
    t.range_h = t.ray.head<2>().norm();
    const float z_cam = std::max( kMinZCam, t.ray.dot( R.col( 2 ) ) );
    t.sa2 = axialVariance( z_cam );
    t.sl2 = lateralVariance( z_cam );
    return t;
  }

  float verticalFromTerms( const PrecomputedTerms &t, const Eigen::Matrix3f &R,
                           const Eigen::Matrix<double, 6, 6> &pose_covariance, float resolution ) const
  {
    // Sigma_world(2,2) = (R(2,0)^2 + R(2,1)^2) * sl2 + R(2,2)^2 * sa2.
    const float r20 = R( 2, 0 ), r21 = R( 2, 1 ), r22 = R( 2, 2 );
    const float sigma_sensor_z_sq = ( r20 * r20 + r21 * r21 ) * t.sl2 + r22 * r22 * t.sa2;

    float sigma_pose_z_sq;
    if ( hasPoseCovarianceVertical( pose_covariance ) ) {
      sigma_pose_z_sq = computePoseVarianceDiagonal( t.range_h, pose_covariance );
    } else {
      sigma_pose_z_sq = pose_fallback.sigma_0_sq + pose_fallback.k1 * t.ray.squaredNorm();
    }

    const float sigma_disc_sq = resolution * resolution / 12.0f;
    return sigma_sensor_z_sq + sigma_pose_z_sq + sigma_disc_sq;
  }

  Eigen::Matrix2f horizontalFromTerms( const PrecomputedTerms &t, const Eigen::Matrix3f &R,
                                       const Eigen::Matrix<double, 6, 6> &pose_covariance ) const
  {
    // Direct top-left 2x2 of R * diag(sl2, sl2, sa2) * R^T.
    const float r00 = R( 0, 0 ), r01 = R( 0, 1 ), r02 = R( 0, 2 );
    const float r10 = R( 1, 0 ), r11 = R( 1, 1 ), r12 = R( 1, 2 );
    Eigen::Matrix2f C;
    C( 0, 0 ) = ( r00 * r00 + r01 * r01 ) * t.sl2 + r02 * r02 * t.sa2;
    C( 1, 1 ) = ( r10 * r10 + r11 * r11 ) * t.sl2 + r12 * r12 * t.sa2;
    C( 0, 1 ) = ( r00 * r10 + r01 * r11 ) * t.sl2 + r02 * r12 * t.sa2;
    C( 1, 0 ) = C( 0, 1 );

    if ( hasPoseCovarianceHorizontal( pose_covariance ) ) {
      C( 0, 0 ) += static_cast<float>( pose_covariance( 0, 0 ) );
      C( 1, 1 ) += static_cast<float>( pose_covariance( 1, 1 ) );
      C( 0, 1 ) += static_cast<float>( pose_covariance( 0, 1 ) );
      C( 1, 0 ) = C( 0, 1 );
      // Yaw uncertainty rotates the horizontal point offset: contributes range_h^2 * sigma_yaw^2
      // orthogonal to the horizontal ray direction.
      if ( t.range_h > 1e-6f ) {
        const Eigen::Vector2f bdir = t.ray.head<2>() / t.range_h;
        const float bx = bdir.x(), by = bdir.y();
        const float sigma_yaw_sq = static_cast<float>( pose_covariance( 5, 5 ) );
        const float yaw_term = t.range_h * t.range_h * sigma_yaw_sq;
        C( 0, 0 ) += by * by * yaw_term;
        C( 1, 1 ) += bx * bx * yaw_term;
        C( 0, 1 ) -= bx * by * yaw_term;
        C( 1, 0 ) = C( 0, 1 );
      }
    } else {
      const float sigma_h_sq = pose_fallback.sigma_0_sq + pose_fallback.k1 * t.ray.squaredNorm();
      C( 0, 0 ) += sigma_h_sq;
      C( 1, 1 ) += sigma_h_sq;
    }
    return C;
  }

public:
  float computeVerticalVariance( const Eigen::Vector3f &sensor_pos,
                                 const Eigen::Matrix3f &sensor_rotation, const Eigen::Vector3f &point,
                                 const Eigen::Matrix<double, 6, 6> &pose_covariance,
                                 float resolution ) const override
  {
    const PrecomputedTerms t = precomputeTerms( sensor_pos, sensor_rotation, point );
    return verticalFromTerms( t, sensor_rotation, pose_covariance, resolution );
  }

  Eigen::Matrix2f
  computeHorizontalCovariance( const Eigen::Vector3f &sensor_pos,
                               const Eigen::Matrix3f &sensor_rotation, const Eigen::Vector3f &point,
                               const Eigen::Matrix<double, 6, 6> &pose_covariance ) const override
  {
    const PrecomputedTerms t = precomputeTerms( sensor_pos, sensor_rotation, point );
    return horizontalFromTerms( t, sensor_rotation, pose_covariance );
  }

  MeasurementCovariance computeFullCovariance( const Eigen::Vector3f &sensor_pos,
                                               const Eigen::Matrix3f &sensor_rotation,
                                               const Eigen::Vector3f &point,
                                               const Eigen::Matrix<double, 6, 6> &pose_covariance,
                                               float resolution ) const override
  {
    const PrecomputedTerms t = precomputeTerms( sensor_pos, sensor_rotation, point );
    return { verticalFromTerms( t, sensor_rotation, pose_covariance, resolution ),
             horizontalFromTerms( t, sensor_rotation, pose_covariance ) };
  }
};

} // namespace map_bag::integrators

#endif // MAP_BAG_INTEGRATORS_NOISE_MODELS_DEPTH_CAMERA_NOISE_MODEL_HPP
