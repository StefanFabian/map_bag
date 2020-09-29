//
// Created by stefan on 24.02.23.
//

#include "eigen_tests.h"
#include "map_bag/map.hpp"
#include "map_bag/math/index.hpp"
#include "map_bag/math/interpolation.hpp"
#include "output.h"

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

TEST( Interpolation, bilinear )
{
  Vector2d origin( 0.0, 0.0 );
  GridMap<double> map( 2, 3 );
  // clang-format off
  map << 1, 2, 5,
         3, 4, 6;
  // clang-format on

  // Direct indices
  EXPECT_NEAR( interpolation::bilinear( map, { 0, 0 } ), 1, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 1, 0 } ), 3, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 1, 1 } ), 4, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0, 1 } ), 2, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0, 2 } ), 5, 1E-4 );

  // Halfway between
  EXPECT_NEAR( interpolation::bilinear( map, { 0.5, 0 } ), 2, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0.5, 0.5 } ), 2.5, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0, 0.5 } ), 1.5, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 1, 0.5 } ), 3.5, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0.5, 1 } ), 3, 1E-4 );

  // Pseudo-random
  EXPECT_NEAR( interpolation::bilinear( map, { 0, 0.2 } ), 1.2, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 1, 0.6 } ), 3.6, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0.25, 1 } ), 2.5, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0.25, 0.6 } ), 2.1, 1E-4 );
  EXPECT_NEAR( interpolation::bilinear( map, { 0.25, 1.4 } ), 3.6, 1E-4 );
}

TEST( Index, snapping )
{
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( math::snapToCellCenter( Vector2d( 0.1, 0.1 ), 1 ),
                                  Vector2d( 0.5, 0.5 ), 1e-4 ) );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( math::snapToCellCenter( Vector2d( 0.4, -0.3 ), 1 ),
                                  Vector2d( 0.5, -0.5 ), 1e-4 ) );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( math::snapToCellCenter( Vector2d( 0.4, -0.3 ), 0.5 ),
                                  Vector2d( 0.25, -0.25 ), 1e-4 ) );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( math::snapToCellCenter( Vector2d( 0.301, -0.299 ), 0.3 ),
                                  Vector2d( 0.45, -0.15 ), 1e-4 ) );

  // Block snapping
  // Test with positive coordinates
  Vector2d snapped = math::snapBlockOriginToCellGrid( Vector2d( 1.2, 1.9 ), 3, 3, 1 );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( snapped, Vector2d( 1.5, 1.5 ), 1e-4 ) );

  // Test with negative coordinates
  snapped = math::snapBlockOriginToCellGrid( Vector2d( -2.4, -1.6 ), 3, 3, 1 );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( snapped, Vector2d( -2.5, -1.5 ), 1e-4 ) );

  // Test with even grid size
  snapped = math::snapBlockOriginToCellGrid( Vector2d( 0.9, 1.4 ), 4, 4, 1 );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( snapped, Vector2d( 1, 1 ), 1e-4 ) );

  // Test with zero coordinates
  snapped = math::snapBlockOriginToCellGrid( Vector2d( 0, 0 ), 4, 4, 1 );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( snapped, Vector2d( 0, 0 ), 1e-4 ) );

  // Test with non-integer resolution
  snapped = math::snapBlockOriginToCellGrid( Vector2d( 0.9, 1.49 ), 3, 3, 0.5 );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( snapped, Vector2d( 0.75, 1.25 ), 1e-4 ) );
}

TEST( Index, bidirectional )
{
  Vector2d origin( 0.0, 0.0 );
  Vector2d coordinate, perturbed_coordinate;
  Eigen::Index rows = 50;
  Eigen::Index cols = 20;
  double resolution = 0.05;
  double row = 4;
  double col = 10;
  coordinate = math::indexToCoordinate( origin, rows, cols, row, col, resolution );
  Eigen::Index row_out, col_out;
  ASSERT_TRUE(
      math::coordinateToIndex( origin, rows, cols, coordinate, row_out, col_out, resolution ) );
  EXPECT_NEAR( row_out, row, 1e-4 );
  EXPECT_NEAR( col_out, col, 1e-4 );
  // Test that the coordinate from Index is at the center of that Index, that is, we can go up to
  // half the resolution in either direction without changing row and col.
  perturbed_coordinate = coordinate + Vector2d( 0.495, 0.495 ) * resolution;
  ASSERT_TRUE( math::coordinateToIndex( origin, rows, cols, perturbed_coordinate, row_out, col_out,
                                        resolution ) );
  EXPECT_NEAR( row_out, row, 1e-4 );
  EXPECT_NEAR( col_out, col, 1e-4 );
  perturbed_coordinate = coordinate - Vector2d( 0.495, 0.495 ) * resolution;
  ASSERT_TRUE( math::coordinateToIndex( origin, rows, cols, perturbed_coordinate, row_out, col_out,
                                        resolution ) );
  EXPECT_NEAR( row_out, row, 1e-4 );
  EXPECT_NEAR( col_out, col, 1e-4 );

  // Test that we can compute the index offset between two layers via the location
  Vector2d origin2( 0.5, 0.5 );
  Eigen::Index row2_out, col2_out;
  row = 30;
  col = 15;
  coordinate = math::indexToCoordinate( origin, rows, cols, row, col, resolution );
  // Coordinate should be around (0.25, 0.25)
  ASSERT_TRUE(
      math::coordinateToIndex( origin2, rows, cols, coordinate, row2_out, col2_out, resolution ) );
  EXPECT_EQ( row2_out, 20 );
  EXPECT_EQ( col2_out, 5 );
}

TEST( Index, coordinateIndex )
{
  Vector2d coord;
  coord = math::indexToCoordinate( Vector2d::Zero(), 4, 4, 1, 1, 1 );
  ASSERT_TRUE( EIGEN_VECTOR_NEAR( coord, Vector2d( -0.5, -0.5 ), 1e-4 ) );
  MapRealIndex rindex;
  EXPECT_TRUE( math::coordinateToIndex( Vector2d::Zero(), 2, 2, coord, rindex.row, rindex.col, 2 ) );
  ASSERT_EQ( rindex, MapRealIndex( 0.25, 0.25 ) );

  // Failed cases
  MapIndex index;
  EXPECT_TRUE( math::coordinateToIndex( Vector2d( 22.5, 0.5 ), 20, 20, Vector2d( 22.751, 0.0 ),
                                        index.row, index.col, 0.05 ) )
      << index;
  ASSERT_EQ( index, MapIndex( 15, 0 ) );
}

TEST( Index, blockOriginOdd )
{
  const Vector2d map_origin( 0, 0 );
  const Eigen::Index rows = 3, cols = 3;
  const double resolution = 1;
  // Map spans from [-1.5, -1.5] to [1.5, 1.5]
  BlockIndices block{};

  // Min / max Point overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.49, -0.49 }, { 1.49, 1.49 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 1, 2, 2 } ) );
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.51, -0.51 }, { 1.49, 1.49 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 0, 0, 3, 3 } ) );
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.49, -0.49 }, { 1.51, 1.49 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 1, 3, 2 } ) );
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.51, -0.49 }, { 1.49, 1.51 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 0, 1, 3, 3 } ) );

  // Block overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { 0, 0 }, 3, 3, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 0, 0, 3, 3 } ) );
  block =
      math::blockCoordinatesToIndices( map_origin, rows, cols, { 0.99, -0.51 }, 2, 1, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 0, 2, 1 } ) );
}

TEST( Index, blockEven )
{
  const Vector2d map_origin( -0.5, 0.5 );
  const Eigen::Index rows = 4;
  const Eigen::Index cols = 4;
  const double resolution = 1;
  // Map spans from [-2.5, -1.5] to [1.5, 2.5]
  BlockIndices block{};
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.49, -0.51 }, { 1.49, 1.49 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 2, 0, 2, 3 } ) );
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.51, -0.49 }, { 1.49, 1.51 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 1, 3, 3 } ) );

  // Block overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { 0, 0 }, 3, 3, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 0, 3, 3 } ) );
  block =
      math::blockCoordinatesToIndices( map_origin, rows, cols, { 0.99, -0.49 }, 2, 1, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 2, 1, 2, 1 } ) );
}

TEST( Index, blockDecimalResolutionOdd )
{
  const Vector2d map_origin( 0, 0 );
  const Eigen::Index rows = 3;
  const Eigen::Index cols = 3;
  const double resolution = 0.5;
  // Map spans from [-0.75, -0.75] to [0.75, 0.75]
  BlockIndices block{};

  // Min / max Point overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.24, -0.26 }, { 0.26, 0.24 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 0, 2, 2 } ) );
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.24, -0.26 }, { 0.24, 0.24 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 0, 1, 2 } ) );

  // Block overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { 0, 0 }, 3, 3, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 0, 0, 3, 3 } ) );
  block =
      math::blockCoordinatesToIndices( map_origin, rows, cols, { 0.49, -0.26 }, 2, 1, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 0, 2, 1 } ) );
}

TEST( Index, blockDecimalResolutionEven )
{
  const Vector2d map_origin( -0.25, 0.25 );
  const Eigen::Index rows = 4, cols = 4;
  const double resolution = 0.5;
  // Map spans from [-1.25, -0.75] to [0.75, 1.25]
  BlockIndices block{};

  // Min / max Point overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.24, -0.26 }, { 0.26, 0.24 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 2, 0, 2, 2 } ) );
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { -0.24, -0.26 }, { 0.24, 0.24 },
                                           resolution );
  ASSERT_EQ( block, ( BlockIndices{ 2, 0, 1, 2 } ) );

  // Block overload
  block = math::blockCoordinatesToIndices( map_origin, rows, cols, { 0, 0 }, 3, 3, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 1, 0, 3, 3 } ) );
  block =
      math::blockCoordinatesToIndices( map_origin, rows, cols, { 0.49, -0.26 }, 2, 1, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 2, 0, 2, 1 } ) );
  block =
      math::blockCoordinatesToIndices( map_origin, rows, cols, { 0.51, -0.24 }, 2, 1, resolution );
  ASSERT_EQ( block, ( BlockIndices{ 3, 1, 2, 1 } ) );
}

TEST( Index, scale )
{
  const Eigen::Index rows = 4, cols = 4;
  const double resolution = 0.5;
  std::tuple<Eigen::Index, Eigen::Index> scaled;
  MapRealIndex scaled_index;
  scaled = math::scaleMapSize( rows, cols, 1, 0.5 );
  ASSERT_EQ( scaled, std::make_tuple( 8, 8 ) );
  scaled = math::scaleMapSize( rows, cols, 1, 2 );
  ASSERT_EQ( scaled, std::make_tuple( 2, 2 ) );
  // For an arbitrary scale which is not a power of 2, the cells will not align perfectly
  // For a scale of 0.3, we have 13.33 cells in each direction, which we round up to 14 to ensure
  // that the entire elevation is covered
  scaled = math::scaleMapSize( rows, cols, 1, 0.3 );
  ASSERT_EQ( scaled, std::make_tuple( 14, 14 ) );
  // If we just double resolution, an index in a cell center would now fall on a cell edge
  scaled_index = math::scaleIndex( MapRealIndex{ 2, 2 }, 4, 4, 1, 8, 8, 0.5 );
  ASSERT_EQ( scaled_index, MapRealIndex( 4.5, 4.5 ) );
  scaled_index = math::scaleIndex( MapRealIndex{ 2, 2 }, 4, 4, 1, 9, 9, 0.5 );
  ASSERT_EQ( scaled_index, MapRealIndex( 5, 5 ) );
  // If we half the resolution, it will be in one of the quadrants either at -0,25 or +0,25 of a cell.
  scaled_index = math::scaleIndex( MapRealIndex{ 2, 1 }, 4, 4, 1, 2, 2, 2 );
  ASSERT_EQ( scaled_index, MapRealIndex( 0.75, 0.25 ) );
  scaled_index = math::scaleIndex( MapIndex{ 2, 1 }, 4, 4, 1, 2, 2, 2 );
  ASSERT_EQ( scaled_index, MapRealIndex( 1, 0 ) );
}

TEST( Index, offset )
{
  Map map1( 3, 3, Vector3d::Zero(), 1 );
  Map map2( 3, 3, Vector3d( -1, -2, 0 ), 1 );
  // Map1 spans from (-1.5, -1.5) to (1.5, 1.5)
  // Map2 spans from (-2.5, -3.5) to (0.5, -0.5)
  // Index 0, 0 in Map1 is at -1, -1 which is index 1, 2 in Map2
  MapIndex offset = math::computeOffset( map1, map2 );
  ASSERT_EQ( offset, MapIndex( 1, 2 ) );
  offset = math::computeOffset( map2, map1 );
  ASSERT_EQ( offset, MapIndex( -1, -2 ) );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
