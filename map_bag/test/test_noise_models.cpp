//
// Created by Stefan Fabian on 15.04.26.
//

#include <gtest/gtest.h>
#include <map_bag/integrators/noise_models/depth_camera_noise_model.hpp>
#include <map_bag/integrators/noise_models/lidar_noise_model.hpp>
#include <map_bag/integrators/noise_models/tof_depth_camera_noise_model.hpp>

using namespace map_bag::integrators;

namespace
{
constexpr float kTol = 1e-5f;

Eigen::Matrix<double, 6, 6> zeroPoseCov() { return Eigen::Matrix<double, 6, 6>::Zero(); }
} // namespace

TEST( DepthCameraNoiseModel, AxialVarianceClosedForm )
{
  DepthCameraNoiseModel m;
  m.focal_length_px = 600.0f;
  m.baseline_m = 0.05f;
  m.disparity_sigma_px = 0.3f;
  m.axial_sigma_0_sq = 1e-4f;
  m.angular_noise = 0.0f;

  // sigma_axial^2(z) = sigma_0_sq + (sigma_d / (f*b))^2 * z^4
  const float fb = m.focal_length_px * m.baseline_m;
  const float k_quad = ( m.disparity_sigma_px * m.disparity_sigma_px ) / ( fb * fb );
  for ( float z : { 1.0f, 2.0f, 5.0f } ) {
    const float expected = m.axial_sigma_0_sq + k_quad * z * z * z * z;
    EXPECT_NEAR( m.axialVariance( z ), expected, kTol );
  }
}

TEST( DepthCameraNoiseModel, IdentityRotationVerticalEqualsAxial )
{
  DepthCameraNoiseModel m;
  m.angular_noise = 0.0f;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;

  const Eigen::Vector3f sensor_pos = Eigen::Vector3f::Zero();
  const Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
  // Camera optical axis is +z; place point on +z so vertical == axial.
  const Eigen::Vector3f point( 0.0f, 0.0f, 3.0f );
  const float v = m.computeVerticalVariance( sensor_pos, R, point, zeroPoseCov(), 0.0f );
  EXPECT_NEAR( v, m.axialVariance( 3.0f ), 1e-4f );
}

TEST( DepthCameraNoiseModel, OpticalAxisAlongWorldXMovesAxialToHorizontal )
{
  DepthCameraNoiseModel m;
  m.angular_noise = 0.0f;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;

  const Eigen::Vector3f sensor_pos = Eigen::Vector3f::Zero();
  // Rotation that takes camera +z to world +x.
  Eigen::Matrix3f R;
  // R columns are (cam_x, cam_y, cam_z) expressed in world frame.
  R.col( 0 ) = Eigen::Vector3f::UnitY(); // cam x -> world y
  R.col( 1 ) = Eigen::Vector3f::UnitZ(); // cam y -> world z
  R.col( 2 ) = Eigen::Vector3f::UnitX(); // cam z -> world x
  const Eigen::Vector3f point( 4.0f, 0.0f, 0.0f );

  const float vert = m.computeVerticalVariance( sensor_pos, R, point, zeroPoseCov(), 0.0f );
  // angular_noise=0 -> only axial term, and axial axis is world x, so Sigma_world(2,2) = 0.
  EXPECT_NEAR( vert, 0.0f, 1e-4f );

  Eigen::Matrix2f H = m.computeHorizontalCovariance( sensor_pos, R, point, zeroPoseCov() );
  // Axial variance is along world x, so (0,0) carries it; (1,1) is 0; off-diagonals 0.
  EXPECT_NEAR( H( 0, 0 ), m.axialVariance( 4.0f ), 1e-4f );
  EXPECT_NEAR( H( 1, 1 ), 0.0f, 1e-4f );
  EXPECT_NEAR( H( 0, 1 ), 0.0f, 1e-4f );
}

TEST( DepthCameraNoiseModel, LateralIsAngularNoiseTimesDepth )
{
  DepthCameraNoiseModel m;
  m.disparity_sigma_px = 0.0f;
  m.axial_sigma_0_sq = 0.0f;
  m.angular_noise = 0.003f;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;

  // Identity rotation; point on +z (camera axis = world z).
  const Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
  const Eigen::Vector3f sensor_pos = Eigen::Vector3f::Zero();
  const Eigen::Vector3f point( 0.0f, 0.0f, 2.0f );
  Eigen::Matrix2f H = m.computeHorizontalCovariance( sensor_pos, R, point, zeroPoseCov() );
  const float expected = ( m.angular_noise * 2.0f ) * ( m.angular_noise * 2.0f );
  // Identity rotation: top-left 2x2 of diag(sl2, sl2, sa2) is diag(sl2, sl2).
  EXPECT_NEAR( H( 0, 0 ), expected, kTol );
  EXPECT_NEAR( H( 1, 1 ), expected, kTol );
  EXPECT_NEAR( H( 0, 1 ), 0.0f, kTol );
}

TEST( ToFDepthCameraNoiseModel, AxialVarianceClosedForm )
{
  ToFDepthCameraNoiseModel m;
  m.axial_sigma_0_sq = 1e-4f;
  m.axial_k_lin = 5e-4f;
  m.axial_k_quad = 1e-5f;
  for ( float z : { 1.0f, 2.0f, 5.0f } ) {
    const float z2 = z * z;
    const float expected = m.axial_sigma_0_sq + m.axial_k_lin * z2 + m.axial_k_quad * z2 * z2;
    EXPECT_NEAR( m.axialVariance( z ), expected, kTol );
  }
}

TEST( ToFDepthCameraNoiseModel, IdentityRotationVerticalEqualsAxial )
{
  ToFDepthCameraNoiseModel m;
  m.angular_noise = 0.0f;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;
  const Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
  const Eigen::Vector3f sensor_pos = Eigen::Vector3f::Zero();
  const Eigen::Vector3f point( 0.0f, 0.0f, 2.5f );
  const float v = m.computeVerticalVariance( sensor_pos, R, point, zeroPoseCov(), 0.0f );
  EXPECT_NEAR( v, m.axialVariance( 2.5f ), 1e-4f );
}

TEST( LidarNoiseModel, HorizontalRadialIncludesElevationAngularJitter )
{
  // For a tilted beam, elevation-angle jitter sweeps the beam radially in the xy-plane
  // by r*sin(el). Variance contribution: range^2 * sin^2(el) * sigma_a^2 = range^2 * u_z^2 * sigma_a^2.
  LidarNoiseModel m;
  m.base_variance = 0.0f;
  m.range_coefficient = 0.0f; // isolate angular contribution
  m.angular_noise = 0.01f;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;
  const Eigen::Vector3f sensor_pos = Eigen::Vector3f::Zero();
  // Beam along +x in xy with 45 deg elevation: ray = (1, 0, 1), r^2 = 2, u_z^2 = 1/2, cos_el^2 = 1/2.
  const Eigen::Vector3f point( 1.0f, 0.0f, 1.0f );
  const Eigen::Matrix2f H =
      m.computeHorizontalCovariance( sensor_pos, Eigen::Matrix3f::Identity(), point, zeroPoseCov() );
  const float sigma_a_sq = m.angular_noise * m.angular_noise;
  // beam_dir = (1,0): radial direction is x, tangential is y.
  const float expected_radial = 2.0f * 0.5f * sigma_a_sq; // range_sq * u_z_sq * sigma_a^2
  const float expected_tangential = 2.0f * sigma_a_sq;    // range_sq * sigma_a^2
  EXPECT_NEAR( H( 0, 0 ), expected_radial, kTol );
  EXPECT_NEAR( H( 1, 1 ), expected_tangential, kTol );
  EXPECT_NEAR( H( 0, 1 ), 0.0f, kTol );
}

TEST( LidarNoiseModel, HorizontalBeamHasNoAngularRadialContribution )
{
  // For a horizontal beam (u_z = 0) angular jitter is purely tangential/vertical, never radial.
  LidarNoiseModel m;
  m.base_variance = 0.0f;
  m.range_coefficient = 0.0f;
  m.angular_noise = 0.05f;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;
  const Eigen::Vector3f point( 3.0f, 0.0f, 0.0f );
  const Eigen::Matrix2f H = m.computeHorizontalCovariance(
      Eigen::Vector3f::Zero(), Eigen::Matrix3f::Identity(), point, zeroPoseCov() );
  EXPECT_NEAR( H( 0, 0 ), 0.0f, kTol ); // radial: no range noise, no angular contribution
  EXPECT_NEAR( H( 1, 1 ), 9.0f * m.angular_noise * m.angular_noise, kTol );
}

TEST( LidarNoiseModel, IgnoresRotation )
{
  LidarNoiseModel m;
  m.pose_fallback.sigma_0_sq = 0.0f;
  m.pose_fallback.k1 = 0.0f;
  const Eigen::Vector3f sensor_pos = Eigen::Vector3f::Zero();
  const Eigen::Vector3f point( 1.0f, 2.0f, 3.0f );
  const Eigen::Matrix3f R_id = Eigen::Matrix3f::Identity();
  Eigen::Matrix3f R_yaw90;
  R_yaw90 << 0, -1, 0, 1, 0, 0, 0, 0, 1;

  const float v_id = m.computeVerticalVariance( sensor_pos, R_id, point, zeroPoseCov(), 0.05f );
  const float v_rot = m.computeVerticalVariance( sensor_pos, R_yaw90, point, zeroPoseCov(), 0.05f );
  EXPECT_NEAR( v_id, v_rot, kTol );
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
