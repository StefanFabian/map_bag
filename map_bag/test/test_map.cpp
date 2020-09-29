//
// Created by stefan on 06.09.24.
//
#include "eigen_tests.h"
#include "output.h"

#include "map_bag/edit/map_bag_writer.hpp"
#include "map_bag/map_bag.hpp"

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

TEST( MapTest, originSnapping )
{
  hector_math::GridMap<float> gridmap( 4, 2 );
  // @formatter:off
  // clang-format off
  gridmap << 1, 2,
             3, 4,
             5, 6,
             7, 8;
  // @formatter:on
  // clang-format on
  // In reality, you hopefully do not have such a large deviation from the snapped origin
  // Map goes from [-2, 0] to [2, 2]
  Map::SharedPtr map = std::make_shared<Map>( gridmap, Vector3d( 0.3, 0.6, 0 ), 1 );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), ( Vector3d{ 0, 1, 0 } ), 1E-6 ) );
  MapIndex index;
  ASSERT_TRUE( map->getIndexAt( Vector2d( -0.99, 0.01 ), index ) ) << index;
  ASSERT_EQ( index, ( MapIndex( 1, 0 ) ) );
  ASSERT_TRUE( map->getIndexAt( Vector2d( -0.01, 0.99 ), index ) ) << index;
  ASSERT_EQ( index, ( MapIndex( 1, 0 ) ) );
  ASSERT_EQ( map->getElevationAt( Vector2d( -0.99, 0.01 ) ),
             map->getElevationAt( Vector2d( -0.01, 0.99 ) ) );

  gridmap.conservativeResize( 2, 2 );
  // Map goes from [-1, -1] to [1, 1]
  map = std::make_shared<Map>( gridmap, Vector3d( 0.2, 0.3, 0.5 ), 1 );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), Vector3d( 0, 0, 0.5 ), 1E-6 ) );
  ASSERT_FALSE( map->getIndexAt( Vector2d( -1.01, -1.01 ), index ) );
  ASSERT_TRUE( map->getIndexAt( Vector2d( -0.99, -0.99 ), index ) );
  ASSERT_EQ( index, ( MapIndex( 0, 0 ) ) );
  ASSERT_TRUE( map->getIndexAt( Vector2d( -0.01, -0.01 ), index ) );
  ASSERT_EQ( index, ( MapIndex( 0, 0 ) ) );
  ASSERT_EQ( map->getElevationAt( Vector2d( -0.99, -0.99 ) ),
             map->getElevationAt( Vector2d( -0.01, -0.01 ) ) );

  // Map goes from [-2, -1] to [0, 1]
  map = std::make_shared<Map>( gridmap, Vector3d( -0.6, 0.1, 0.2 ), 1 );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), Vector3d( -1, 0, 0.2 ), 1E-6 ) );
  ASSERT_EQ( map->getElevationAt( Vector2d( -1.99, 0.01 ) ),
             map->getElevationAt( Vector2d( -1.01, 0.99 ) ) );
}

TEST( MapTest, index )
{
  Map::SharedPtr map = std::make_shared<Map>( 20, 20, Vector3d::Zero(), 1, "map", 2, 4 );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), hector_math::Vector3d( 0.0, 0.0, 0 ), 1E-5 ) );
  Vector2d location = map->get2DLocationForIndex( { 10, 10 } );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( location, Vector2d( 0.5, 0.5 ), 1E-6 ) ) << "Index (10, 10)";
  location = map->get2DLocationForIndex( { 0, 0 } );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( location, Vector2d( -9.5, -9.5 ), 1E-6 ) ) << "Index (0, 0)";
  MapIndex index;
  ASSERT_TRUE( map->getIndexAt( location.topRows<2>(), index ) );
  ASSERT_EQ( index, ( MapIndex( 0, 0 ) ) );

  map = std::make_shared<Map>( 21, 21, Vector3d( 0.5, 0.5, 0 ), 1, "map", 2, 4 );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), hector_math::Vector3d( 0.5, 0.5, 0 ), 1E-5 ) );
  location = map->get2DLocationForIndex( { 0, 0 } );
  ASSERT_TRUE( map->getIndexAt( location, index ) );
  ASSERT_EQ( index, ( MapIndex( 0, 0 ) ) );
}

TEST( MapTest, resize )
{
  hector_math::GridMap<float> gridmap( 2, 2 );
  // clang-format off
  gridmap << 1, 2,
             3, 4;
  // clang-format on
  Map::SharedPtr map = std::make_shared<Map>( gridmap, Vector3d::Zero(), 1 );
  MapBag::SharedPtr map_bag = std::make_shared<MapBag>( 1, "map" );
  MapBagWriter::UniquePtr writer = map_bag->lockForWrite();
  writer->addMap( map );
  {
    auto &map_writer = writer->getWriterForMap( map );
    Eigen::Index row = 1;
    Eigen::Index col = -1;
    map_writer.resizeToFit( row, col, 2, 2 );
  }
  writer.reset();

  ASSERT_EQ( map->rows(), 3L );
  ASSERT_EQ( map->cols(), 3L );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( ( map->elevation().block<2, 2>( 0, 1 ) ), gridmap, 1E-5 ) )
      << map->elevation();
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), Vector3d( 0.5, -0.5, 0 ), 1E-5 ) );

  writer = map_bag->lockForWrite();
  {
    auto &map_writer = writer->getWriterForMap( map );
    Eigen::Index row = -4;
    Eigen::Index col = 10;
    map_writer.resizeToFit( row, col, 8, 8 );
  }
  writer.reset();

  ASSERT_EQ( map->rows(), 8L );
  ASSERT_EQ( map->cols(), 18L );
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( ( map->elevation().block<2, 2>( 4, 1 ) ), gridmap, 1E-5 ) )
      << map->elevation();
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( map->origin(), Vector3d( -1, 7, 0 ), 1E-5 ) );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
