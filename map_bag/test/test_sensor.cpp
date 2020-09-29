//
// Created by stefan.
//

#include <gtest/gtest.h>
#include <map_bag/integrators/sensor.hpp>

using namespace map_bag::integrators;

namespace
{
constexpr float deg( float d ) { return d * static_cast<float>( M_PI ) / 180.0f; }
} // namespace

TEST( SensorFieldOfView, PointAheadInPlaneIsInside )
{
  Sensor s;
  s.vertical_fov_min = deg( -10.0f );
  s.vertical_fov_max = deg( 10.0f );
  // Zero elevation, zero azimuth -> inside.
  EXPECT_TRUE( s.isInFieldOfView( Eigen::Vector3d( 3.0, 0.0, 0.0 ) ) );
}

TEST( SensorFieldOfView, PointAboveVerticalFovIsOutside )
{
  Sensor s;
  s.vertical_fov_min = deg( -10.0f );
  s.vertical_fov_max = deg( 10.0f );
  // elevation = atan2(1, 1) = 45 deg > 10 deg -> outside.
  EXPECT_FALSE( s.isInFieldOfView( Eigen::Vector3d( 1.0, 0.0, 1.0 ) ) );
}

TEST( SensorFieldOfView, OrientationRotatesVerticalFov )
{
  Sensor s;
  s.vertical_fov_min = deg( -10.0f );
  s.vertical_fov_max = deg( 10.0f );
  const Eigen::Vector3d p( 1.0, 0.0, 1.0 ); // 45 deg world elevation, outside with identity pose
  EXPECT_FALSE( s.isInFieldOfView( p ) );
  // Pitch the sensor so its forward (+x) axis points at p; in the sensor frame p is then dead ahead,
  // i.e. zero elevation -> inside. Verifies the elevation uses the sensor orientation, not just z.
  s.pose.orientation() =
      Eigen::Quaterniond::FromTwoVectors( Eigen::Vector3d::UnitX(), p.normalized() );
  EXPECT_TRUE( s.isInFieldOfView( p ) );
}

TEST( SensorFieldOfView, TranslationOffsetUsesRelativeElevation )
{
  Sensor s;
  s.vertical_fov_min = deg( -10.0f );
  s.vertical_fov_max = deg( 10.0f );
  s.pose.translation() = Eigen::Vector3d( 0.0, 0.0, 1.0 );
  // Same height as the sensor -> zero relative elevation -> inside.
  EXPECT_TRUE( s.isInFieldOfView( Eigen::Vector3d( 2.0, 0.0, 1.0 ) ) );
  // Well above the sensor -> outside the narrow vertical FOV.
  EXPECT_FALSE( s.isInFieldOfView( Eigen::Vector3d( 2.0, 0.0, 3.0 ) ) );
}

TEST( SensorFieldOfView, NarrowHorizontalFovRejectsSidePoints )
{
  Sensor s;
  s.vertical_fov_min = deg( -90.0f );
  s.vertical_fov_max = deg( 90.0f );
  s.horizontal_fov_min = -0.3f;
  s.horizontal_fov_max = 0.3f;
  EXPECT_TRUE( s.isInFieldOfView( Eigen::Vector3d( 1.0, 0.0, 0.0 ) ) );  // azimuth 0
  EXPECT_FALSE( s.isInFieldOfView( Eigen::Vector3d( 0.0, 1.0, 0.0 ) ) ); // azimuth 90 deg
}

TEST( SensorFieldOfView, FullCircleHorizontalFovAcceptsAnyAzimuth )
{
  Sensor s; // defaults: horizontal_fov 0..2pi
  s.vertical_fov_min = deg( -90.0f );
  s.vertical_fov_max = deg( 90.0f );
  for ( double a : { 0.0, M_PI_2, M_PI, -M_PI_2, 2.5, -2.5 } ) {
    EXPECT_TRUE( s.isInFieldOfView( Eigen::Vector3d( std::cos( a ), std::sin( a ), 0.0 ) ) ) << a;
  }
}

TEST( SensorFieldOfView, DepthCameraUsesOpticalForwardAxis )
{
  // Depth cameras deliver data in the REP-103 optical frame (x=right, y=down, z=forward). The FOV
  // bounds are still defined around "forward", so a point down the optical +z axis must be inside
  // and a point down the optical +x axis (camera's right) must be outside.
  Sensor s;
  s.type = SensorType::DEPTH_CAMERA;
  s.horizontal_fov_min = deg( -34.0f );
  s.horizontal_fov_max = deg( 34.0f );
  s.vertical_fov_min = deg( -23.0f );
  s.vertical_fov_max = deg( 23.0f );
  EXPECT_TRUE( s.isInFieldOfView( Eigen::Vector3d( 0.0, 0.0, 3.0 ) ) );  // optical forward (+z)
  EXPECT_FALSE( s.isInFieldOfView( Eigen::Vector3d( 3.0, 0.0, 0.0 ) ) ); // optical right (+x)
  EXPECT_FALSE( s.isInFieldOfView( Eigen::Vector3d( 0.0, 3.0, 0.0 ) ) ); // optical down (+y)
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
