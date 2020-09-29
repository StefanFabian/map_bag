//
// Created by stefan.
//

#include <gtest/gtest.h>

#include <map_bag/integrators/wavefront/map_operations.hpp>
#include <map_bag/integrators/wavefront/map_patch.hpp>

#include <cmath>
#include <functional>
#include <memory>

using namespace map_bag::integrators::wavefront;
using map_bag::Grid2D;
using map_bag::MapIndex;

namespace
{
//! Builds a WavefrontMapData with the given patch-grid offset and dimensions. Each patch's plane
//! height is z_at(local_row, local_col); checkMerge/combinedPlane only read the patch origin z.
WavefrontMapData makeMapData( MapIndex offset, Eigen::Index rows, Eigen::Index cols,
                              const std::function<double( Eigen::Index, Eigen::Index )> &z_at )
{
  WavefrontMapData data;
  data.offset = offset;
  data.patches = Grid2D<MapPatch::SharedPtr>( rows, cols, nullptr );
  for ( Eigen::Index r = 0; r < rows; ++r ) {
    for ( Eigen::Index c = 0; c < cols; ++c ) {
      auto patch = std::make_shared<MapPatch>();
      patch->origin = Eigen::Vector3d( 0, 0, z_at( r, c ) );
      patch->index = MapIndex( offset.row + r, offset.col + c );
      data.patches( r, c ) = patch;
    }
  }
  return data;
}
} // namespace

// Regression: checkMerge fits the plane in a's local patch frame but indexes the connection grid in
// the union frame (offset = min(a, b)). When a sits below/right of b (a.offset > min) the two
// frames differ; mixing them sampled the plane at the wrong index and wrote connection cells to the
// wrong place, rejecting a valid merge. The shared surface here is the tilted plane z = 0.5 * col
// in a's local column index, which both maps lie on exactly, so the merge must be accepted.
TEST( MapOperations, CheckMergeFrameIndependentWhenANotTopLeft )
{
  const double split = 0.4;
  const Eigen::Index max_size = 100;

  // a is offset two columns right of b. b's local column c maps to a-local column c - 2.
  WavefrontMapData a =
      makeMapData( MapIndex( 0, 2 ), 2, 2, []( Eigen::Index, Eigen::Index c ) { return 0.5 * c; } );
  WavefrontMapData b = makeMapData( MapIndex( 0, 0 ), 2, 2,
                                    []( Eigen::Index, Eigen::Index c ) { return 0.5 * ( c - 2 ); } );

  EXPECT_TRUE( checkMerge( a, b, split, max_size ) );
}

// Regression: a colinear (single-column) patch layout makes the plane normal matrix singular.
// combinedPlane must fall back to a finite flat plane instead of inverting to a NaN plane,
// otherwise every patch reads as "weak" and an obviously valid co-planar merge is rejected.
TEST( MapOperations, ColinearMapsYieldFinitePlaneAndStillMerge )
{
  const double split = 0.4;
  const Eigen::Index max_size = 100;

  // Two vertically stacked single-column maps, all at the same height.
  WavefrontMapData a =
      makeMapData( MapIndex( 0, 0 ), 2, 1, []( Eigen::Index, Eigen::Index ) { return 0.0; } );
  WavefrontMapData b =
      makeMapData( MapIndex( 2, 0 ), 2, 1, []( Eigen::Index, Eigen::Index ) { return 0.0; } );

  const auto plane = combinedPlane( a, b );
  EXPECT_TRUE( std::isfinite( plane.center_plane_z ) );
  EXPECT_TRUE( std::isfinite( plane.gradient_x ) );
  EXPECT_TRUE( std::isfinite( plane.gradient_y ) );

  EXPECT_TRUE( checkMerge( a, b, split, max_size ) );
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
