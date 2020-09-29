#include "eigen_tests.h"
#include <gtest/gtest.h>
#include <map_bag/integrators/sensor.hpp>
#include <map_bag/integrators/wavefront/candidate_patch.hpp>
#include <map_bag/integrators/wavefront/integration/sparse_lidar_integration.hpp>
#include <map_bag/integrators/wavefront/patch_operations.hpp>

using namespace hector_math;
using namespace map_bag;
using namespace map_bag::integrators::wavefront;

TEST( PatchTest, computePlane )
{
  map_bag::integrators::Patch patch;
  hector_math::Isometry3d transform;
  hector_math::Isometry3d expected_transform;
  patch.origin = Vector3d( 0, 0, 0 );
  patch.cells = Grid2D<integrators::Patch::Cell>( 10, 10 );
  patch.gradient_x = 0;
  patch.gradient_y = 0;

  transform = computePatchTransform( patch );
  ASSERT_TRUE( transform.isApprox( hector_math::Isometry3d::Identity() ) ) << transform.matrix();

  patch.gradient_x = 1;
  transform = computePatchTransform( patch );
  EXPECT_TRUE( transform.translation().isApprox( Vector3d( 0, 0, 0 ) ) ) << transform.translation();

  Vector3d point = transform * Vector3d( 1, 0, 1 ).normalized();
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( point, Vector3d( 1, 0, 0 ), 1E-8 ) );

  patch.gradient_x = 0;
  patch.gradient_y = 1;
  transform = computePatchTransform( patch );
  point = transform * Vector3d( 0, 1, 1 ).normalized();
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( point, Vector3d( 0, 1, 0 ), 1E-8 ) );

  patch.origin = Vector3d( 3, 1, 1.2 );
  patch.gradient_x = 0.4;
  patch.gradient_y = 0.6;
  transform = computePatchTransform( patch );
  expected_transform = hector_math::Isometry3d::Identity();
  // clang-format off
  expected_transform.linear() << 0.9285,      0,  -0.3244,
                                      0, 0.8575,  -0.4867,
                                 0.3714, 0.5145,   0.8111;
  expected_transform.linear().transposeInPlace();
  // clang-format on
  expected_transform.translation() = expected_transform.linear() * Vector3d( -3, -1, -1.2 );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( transform.matrix(), expected_transform.matrix(), 1E-3 ) );

  point = transform * Vector3d( 3, 1, 1.2 );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( point, Vector3d( 0, 0, 0 ), 1E-8 ) );

  point = Vector3d( 2.6756, 0.5133, 2.0111 );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( transform * point, Vector3d( 0, 0, 1 ), 1E-3 ) );
  EXPECT_TRUE( patch.planeDistanceTo( point ) > 0 ) << point;

  point = Vector3d( 3.3244, 1.4867, 0.3889 );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( transform * point, Vector3d( 0, 0, -1 ), 1E-3 ) );
  EXPECT_FALSE( patch.planeDistanceTo( point ) > 0 ) << point;
}

TEST( PatchTest, TestComputePatchIndex )
{
  MapIndex idx = map_bag::integrators::computePatchIndex( Vector2d( 1.5, 2.5 ), 10, 0.1 );
  EXPECT_EQ( idx.row, 1 );
  EXPECT_EQ( idx.col, 2 );
}

TEST( PatchTest, CellFieldViews )
{
  using Cell = map_bag::integrators::Patch::Cell;
  Grid2D<Cell> cells( 3, 2 );
  for ( Eigen::Index col = 0; col < cells.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < cells.rows(); ++row ) {
      Cell &cell = cells( row, col );
      cell.ground.value = static_cast<float>( row + 10 * col );
      cell.ground.variance = static_cast<float>( row + 10 * col ) + 0.5f;
      cell.scan.value = -1.0f; // must not be picked up by any of the views
    }
  }

  const auto elevation = map_bag::integrators::elevationView( cells );
  const auto variance = map_bag::integrators::varianceView( cells );
  ASSERT_EQ( elevation.rows(), cells.rows() );
  ASSERT_EQ( elevation.cols(), cells.cols() );

  for ( Eigen::Index col = 0; col < cells.cols(); ++col ) {
    for ( Eigen::Index row = 0; row < cells.rows(); ++row ) {
      EXPECT_FLOAT_EQ( elevation( row, col ), cells( row, col ).ground.value ) << row << ", " << col;
      EXPECT_FLOAT_EQ( variance( row, col ), cells( row, col ).ground.variance )
          << row << ", " << col;
    }
  }
}

TEST( SensorTest, TransformCovarianceWithPose )
{
  using map_bag::integrators::Sensor;

  Sensor sensor;
  sensor.pose = Posed::Identity();
  sensor.pose_covariance = Eigen::Matrix<double, 6, 6>::Zero();
  sensor.pose_covariance( 0, 0 ) = 1.0;
  sensor.pose_covariance( 3, 3 ) = 4.0;

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = Eigen::AngleAxisd( M_PI / 2.0, Eigen::Vector3d::UnitZ() ).toRotationMatrix();
  transform.translation() = Eigen::Vector3d( 0.0, 0.0, 2.0 );

  Sensor transformed = transform * sensor;

  EXPECT_TRUE( transformed.pose.isApprox( transform * sensor.pose ) );
  EXPECT_NEAR( transformed.pose_covariance( 1, 1 ), 1.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 0, 0 ), 16.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 4, 4 ), 4.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 0, 4 ), -8.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 4, 0 ), -8.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 2, 2 ), 0.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 2, 4 ), 0.0, 1e-12 );
  EXPECT_NEAR( transformed.pose_covariance( 4, 2 ), 0.0, 1e-12 );
}

namespace
{
// Flat floor map patch at z=floor_z with every cell known and low variance, as it would look
// after the clearance mechanism collapsed an obstacle column back down to the floor.
MapPatch makeFloorPatch( Eigen::Index n, double resolution, float floor_z, float variance )
{
  WavefrontPatch wp;
  wp.index = MapIndex( 0, 0 );
  wp.cells = Grid2D<integrators::Patch::Cell>( n, n );
  for ( Eigen::Index col = 0; col < n; ++col )
    for ( Eigen::Index row = 0; row < n; ++row ) {
      wp.cells( row, col ).ground.value = floor_z;
      wp.cells( row, col ).ground.variance = variance;
    }
  const auto xy = map_bag::integrators::computePatchOrigin( 0, 0, n, resolution );
  wp.origin = Vector3d( xy.x(), xy.y(), floor_z );
  wp.gradient_x = 0;
  wp.gradient_y = 0;
  wp.min = floor_z;
  wp.max = floor_z;
  wp.plane_valid = true;
  wp.percentage_known = 1.0f;
  return MapPatch( wp );
}

map_bag::integrators::Sensor makeDownwardLidar( const Vector3d &pos )
{
  map_bag::integrators::Sensor sensor;
  sensor.type = map_bag::integrators::SensorType::LIDAR;
  // Point the FOV reference axis (local +x = forward) straight down so the floor cell directly
  // below the sensor lies within the vertical FOV. With identity orientation that cell sits at
  // -90deg elevation, outside the default FOV, and the update's FOV gate would reject it.
  sensor.pose = hector_math::Posed( Eigen::Translation3d( pos ),
                                    Eigen::AngleAxisd( M_PI / 2.0, Eigen::Vector3d::UnitY() ) );
  return sensor;
}
} // namespace

// Reproduces "re-added obstacle does not instantly raise to the highest measurement".
// Separates the two stages: pointBelongsInPatch (the gate) vs collect+integrateScan (the update),
// to localize which stage drops the obstacle point.
TEST( PatchClearance, ReappearingObstacleBlockedByGateNotByIntegration )
{
  using namespace map_bag::integrators::wavefront::sparse_lidar_integration;
  const double resolution = 0.1;
  const Eigen::Index n = 8;
  const float floor_z = 0.0f;
  WavefrontIntegratorSettings settings; // split_threshold=0.5, patch_max_height=1.5
  const map_bag::integrators::Sensor sensor = makeDownwardLidar( { 0.4, 0.4, 2.0 } );

  // Obstacle reappears at the patch centre. 1.0 m is well within patch_max_height (1.5 m) and not
  // "far above" - but it is beyond split_threshold (0.5 m) of the cleared floor cell.
  const Vector3f obstacle( 0.4f, 0.4f, 1.0f );
  // A low bump still within split_threshold for contrast.
  const Vector3f bump( 0.4f, 0.4f, 0.4f );

  {
    MapPatch patch = makeFloorPatch( n, resolution, floor_z, 0.0025f );
    Eigen::Index row, col;
    // Both points share the same xy, so one lookup covers them.
    ASSERT_TRUE( map_bag::math::coordinateToIndex(
        patch.origin.head<2>(), patch.cells.rows(), patch.cells.cols(),
        obstacle.head<2>().cast<double>(), row, col, resolution ) );
    EXPECT_TRUE( pointBelongsInPatch( patch, row, col, bump, settings, resolution ) )
        << "Bump within split_threshold should be accepted.";
    EXPECT_FALSE( pointBelongsInPatch( patch, row, col, obstacle, settings, resolution ) )
        << "GATE BLOCKS the re-appearing obstacle: it is >split_threshold above the cleared cell, "
           "so it never reaches the update.";
  }

  {
    // Bypass the gate and feed the same obstacle point straight to the update: it raises instantly.
    MapPatch patch = makeFloorPatch( n, resolution, floor_z, 0.0025f );
    Eigen::Index row, col;
    ASSERT_TRUE( map_bag::math::coordinateToIndex(
        patch.origin.head<2>(), patch.cells.rows(), patch.cells.cols(),
        obstacle.head<2>().cast<double>(), row, col, resolution ) );
    ASSERT_TRUE( collectInMapPatch( patch, obstacle, sensor, resolution ) );
    integrateScanInMapPatch( patch, sensor, resolution, settings );
    EXPECT_NEAR( patch.cells( row, col ).ground.value, 1.0f, 0.05f )
        << "The replace-high branch raises instantly once the point gets through. "
           "Integration is not the problem - the gate is.";
  }
}

// Regression for "clearing only works in some patches". A floor hit under a vanished obstacle
// must reach the clearing update regardless of where the patch plane sits: on the floor (obstacle
// covers part of the patch) or on the obstacle top (obstacle covers the whole patch). Lower points
// are gated by patch_max_height, not split_threshold.
TEST( PatchClearance, VanishedObstacleClearsRegardlessOfPatchPlane )
{
  using namespace map_bag::integrators::wavefront::sparse_lidar_integration;
  const double resolution = 0.1;
  const Eigen::Index n = 8;
  const float floor_z = 0.0f;
  const float obstacle_z = 1.0f;
  WavefrontIntegratorSettings settings; // split_threshold=0.5, patch_max_height=1.5
  const map_bag::integrators::Sensor sensor = makeDownwardLidar( { 0.4, 0.4, 2.0 } );
  const Vector3f floor_hit( 0.4f, 0.4f, floor_z );

  const auto integrateUntilCleared = [&]( MapPatch &patch, Eigen::Index row, Eigen::Index col ) {
    for ( int i = 0; i < 50 && patch.cells( row, col ).ground.value > 0.05f; ++i ) {
      ASSERT_TRUE( collectInMapPatch( patch, floor_hit, sensor, resolution ) );
      integrateScanInMapPatch( patch, sensor, resolution, settings );
    }
    EXPECT_NEAR( patch.cells( row, col ).ground.value, floor_z, 0.05f );
  };

  {
    // Plane on the floor, single obstacle cell.
    MapPatch patch = makeFloorPatch( n, resolution, floor_z, 0.0025f );
    Eigen::Index row, col;
    ASSERT_TRUE( map_bag::math::coordinateToIndex(
        patch.origin.head<2>(), patch.cells.rows(), patch.cells.cols(),
        floor_hit.head<2>().cast<double>(), row, col, resolution ) );
    patch.cells( row, col ).ground = { obstacle_z, 0.0025f };
    patch.max = obstacle_z;
    ASSERT_TRUE( pointBelongsInPatch( patch, row, col, floor_hit, settings, resolution ) );
    integrateUntilCleared( patch, row, col );
  }

  {
    // Same obstacle cell, but the obstacle covers the patch so the plane sits on the obstacle top.
    MapPatch patch = makeFloorPatch( n, resolution, obstacle_z, 0.0025f );
    Eigen::Index row, col;
    ASSERT_TRUE( map_bag::math::coordinateToIndex(
        patch.origin.head<2>(), patch.cells.rows(), patch.cells.cols(),
        floor_hit.head<2>().cast<double>(), row, col, resolution ) );
    ASSERT_TRUE( pointBelongsInPatch( patch, row, col, floor_hit, settings, resolution ) )
        << "Floor hit is within patch_max_height below the cell and must not be gated by "
           "split_threshold.";
    integrateUntilCleared( patch, row, col );
  }
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
