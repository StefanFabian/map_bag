//
// Created by Stefan Fabian on 24.02.26.
//

#include "eigen_tests.h"

#include <map_bag/edit/map_bag_writer.hpp>
#include <map_bag/layers/default/subsampled_layer.hpp>
#include <map_bag/map_bag.hpp>

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

namespace
{
// Helper to create a MapBag with a 8x8 map, write known elevation data, and add a subsampled layer
struct SubsampledTestFixture {
  MapBag::SharedPtr map_bag;
  Map::SharedPtr map;

  SubsampledTestFixture()
  {
    map_bag = std::make_shared<MapBag>( 0.1 );
    map = std::make_shared<Map>( 8, 8, Vector3d::Zero(), 0.1 );
    map_bag->lockForWrite()->addMap( map );
  }

  void writeElevation( const GridMapf &data )
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &elevation = map_writer.getLayer( "elevation" );
    for ( Eigen::Index r = 0; r < data.rows(); ++r ) {
      for ( Eigen::Index c = 0; c < data.cols(); ++c ) { elevation( r, c ) = data( r, c ); }
    }
  }

  void addSubsampledLayer( int rf, SubsamplingFilter filter, const std::string &name = "" )
  {
    map_bag->addLayer( std::make_shared<SubsampledMapBagLayer>( "elevation", rf, filter, name ) );
  }
};
} // namespace

TEST( SubsampledLayer, averageFilter )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 0.0f );
  // Fill a 2x2 block with known values
  data( 0, 0 ) = 1.0f;
  data( 0, 1 ) = 2.0f;
  data( 1, 0 ) = 3.0f;
  data( 1, 1 ) = 4.0f;
  // Another block
  data( 2, 0 ) = 10.0f;
  data( 2, 1 ) = 20.0f;
  data( 3, 0 ) = 30.0f;
  data( 3, 1 ) = 40.0f;
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average );

  auto layer = f.map->getLayer( "elevation_2" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), 4 );
  EXPECT_EQ( layer->cols(), 4 );
  EXPECT_DOUBLE_EQ( layer->resolution(), 0.2 );

  // Average of [1, 2, 3, 4] = 2.5
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 2.5f );
  // Average of [10, 20, 30, 40] = 25
  EXPECT_FLOAT_EQ( layer->data()( 1, 0 ), 25.0f );
}

TEST( SubsampledLayer, minFilter )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 5.0f );
  data( 0, 0 ) = 1.0f;
  data( 0, 1 ) = 2.0f;
  data( 1, 0 ) = 3.0f;
  data( 1, 1 ) = 4.0f;
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Min );

  auto layer = f.map->getLayer( "elevation_2" );
  ASSERT_NE( layer, nullptr );
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 1.0f );
  EXPECT_FLOAT_EQ( layer->data()( 1, 1 ), 5.0f );
}

TEST( SubsampledLayer, maxFilter )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 0.0f );
  data( 0, 0 ) = 1.0f;
  data( 0, 1 ) = 2.0f;
  data( 1, 0 ) = 3.0f;
  data( 1, 1 ) = 4.0f;
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Max );

  auto layer = f.map->getLayer( "elevation_2" );
  ASSERT_NE( layer, nullptr );
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 4.0f );
  EXPECT_FLOAT_EQ( layer->data()( 1, 1 ), 0.0f );
}

TEST( SubsampledLayer, medianFilter )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 0.0f );
  data( 0, 0 ) = 1.0f;
  data( 0, 1 ) = 2.0f;
  data( 1, 0 ) = 3.0f;
  data( 1, 1 ) = 100.0f; // Outlier
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Median );

  auto layer = f.map->getLayer( "elevation_2" );
  ASSERT_NE( layer, nullptr );
  // Sorted: [1, 2, 3, 100], median (index 2) = 3
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 3.0f );
}

TEST( SubsampledLayer, unknownValuesSkipped )
{
  const float NaN = UnknownValue;
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, NaN );
  data( 0, 0 ) = 1.0f;
  data( 0, 1 ) = NaN;
  data( 1, 0 ) = 3.0f;
  data( 1, 1 ) = NaN;
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average );

  auto layer = f.map->getLayer( "elevation_2" );
  // Average of known values [1, 3] = 2.0
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 2.0f );
}

TEST( SubsampledLayer, allUnknownCellReturnsUnknown )
{
  const float NaN = UnknownValue;
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, NaN );
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average );

  auto layer = f.map->getLayer( "elevation_2" );
  EXPECT_TRUE( IsUnknownValue( layer->data()( 0, 0 ) ) );
}

TEST( SubsampledLayer, resolutionFactor4 )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 1.0f );
  // Fill a 4x4 block with ascending values
  for ( Eigen::Index r = 0; r < 4; ++r ) {
    for ( Eigen::Index c = 0; c < 4; ++c ) { data( r, c ) = static_cast<float>( r * 4 + c ); }
  }
  f.writeElevation( data );
  f.addSubsampledLayer( 4, SubsamplingFilter::Average );

  auto layer = f.map->getLayer( "elevation_4" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), 2 );
  EXPECT_EQ( layer->cols(), 2 );
  EXPECT_DOUBLE_EQ( layer->resolution(), 0.4 );

  // Average of 4x4 block [0..15] / 16 = 7.5
  float expected_avg = 0;
  for ( int i = 0; i < 16; ++i ) expected_avg += static_cast<float>( i );
  expected_avg /= 16.0f;
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), expected_avg );
}

TEST( SubsampledLayer, autoGeneratedName )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 1.0f );
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average );
  f.addSubsampledLayer( 4, SubsamplingFilter::Min );

  EXPECT_TRUE( f.map->hasLayer( "elevation_2" ) );
  EXPECT_TRUE( f.map->hasLayer( "elevation_4" ) );
}

TEST( SubsampledLayer, customName )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 1.0f );
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average, "my_layer" );

  EXPECT_TRUE( f.map->hasLayer( "my_layer" ) );
  EXPECT_FALSE( f.map->hasLayer( "elevation_2" ) );
}

TEST( SubsampledLayer, updatePropagation )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 0.0f );
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average );

  auto layer = f.map->getLayer( "elevation_2" );
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 0.0f );

  // Update elevation and verify subsampled layer is updated
  GridMapf new_data = GridMapf::Constant( 8, 8, 0.0f );
  new_data( 0, 0 ) = 4.0f;
  new_data( 0, 1 ) = 4.0f;
  new_data( 1, 0 ) = 4.0f;
  new_data( 1, 1 ) = 4.0f;
  f.writeElevation( new_data );

  // Should now be average of [4, 4, 4, 4] = 4
  EXPECT_FLOAT_EQ( layer->data()( 0, 0 ), 4.0f );
}

TEST( SubsampledLayer, accessViaBaseIndex )
{
  SubsampledTestFixture f;
  GridMapf data = GridMapf::Constant( 8, 8, 1.0f );
  data( 0, 0 ) = 10.0f;
  data( 0, 1 ) = 10.0f;
  data( 1, 0 ) = 10.0f;
  data( 1, 1 ) = 10.0f;
  f.writeElevation( data );
  f.addSubsampledLayer( 2, SubsamplingFilter::Average );

  auto layer = f.map->getLayer( "elevation_2" );
  // Average of [10, 10, 10, 10] = 10
  // Access via base-resolution indices
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 0, 0 ) ), 10.0f );
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 1, 1 ) ), 10.0f );
  // Cell (1, 0) in rf=2 space = base indices 2-3 in row
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 2, 0 ) ), 1.0f );
}
