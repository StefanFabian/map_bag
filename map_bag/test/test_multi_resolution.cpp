//
// Created by Stefan Fabian on 24.02.26.
//

#include "eigen_tests.h"

#include <map_bag/edit/map_bag_writer.hpp>
#include <map_bag/layers/writable_data_layer.hpp>
#include <map_bag/layers/writable_layer.hpp>
#include <map_bag/map_bag.hpp>
#include <map_bag/math/index.hpp>

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

// === scaleBlockToResolution tests ===

TEST( MultiResolution, scaleBlockIdentity )
{
  BlockIndices block{ 2, 3, 4, 5 };
  auto result = math::scaleBlockToResolution( block, 1, 1, 100, 100 );
  EXPECT_EQ( result.x0, 2 );
  EXPECT_EQ( result.y0, 3 );
  EXPECT_EQ( result.rows, 4 );
  EXPECT_EQ( result.cols, 5 );
}

TEST( MultiResolution, scaleBlockBaseToLower )
{
  // Block [4, 6, 8, 8] in rf=1 space → rf=4 space
  BlockIndices block{ 4, 6, 8, 8 };
  auto result = math::scaleBlockToResolution( block, 1, 4, 10, 10 );
  EXPECT_EQ( result.x0, 1 );   // 4/4 = 1
  EXPECT_EQ( result.y0, 1 );   // 6/4 = 1 (floor)
  EXPECT_EQ( result.rows, 2 ); // ceil(12/4) - 1 = 3 - 1 = 2
  EXPECT_EQ( result.cols, 3 ); // ceil(14/4) - 1 = 4 - 1 = 3
}

TEST( MultiResolution, scaleBlockLowerToBase )
{
  // Block [1, 1, 2, 2] in rf=4 space → rf=1 space
  BlockIndices block{ 1, 1, 2, 2 };
  auto result = math::scaleBlockToResolution( block, 4, 1, 32, 32 );
  EXPECT_EQ( result.x0, 4 );   // 1*4 = 4
  EXPECT_EQ( result.y0, 4 );   // 1*4 = 4
  EXPECT_EQ( result.rows, 8 ); // (1+2)*4 - 4 = 8
  EXPECT_EQ( result.cols, 8 );
}

TEST( MultiResolution, scaleBlockClampsToBounds )
{
  BlockIndices block{ 0, 0, 10, 10 };
  auto result = math::scaleBlockToResolution( block, 1, 4, 3, 3 );
  EXPECT_EQ( result.x0, 0 );
  EXPECT_EQ( result.y0, 0 );
  EXPECT_EQ( result.rows, 3 );
  EXPECT_EQ( result.cols, 3 );
}

TEST( MultiResolution, scaleBlockBetweenFactors )
{
  // Block [0, 0, 2, 2] in rf=2 space → rf=4 space
  BlockIndices block{ 0, 0, 2, 2 };
  auto result = math::scaleBlockToResolution( block, 2, 4, 4, 4 );
  EXPECT_EQ( result.x0, 0 );
  EXPECT_EQ( result.y0, 0 );
  EXPECT_EQ( result.rows, 1 ); // ceil(4/4) = 1
  EXPECT_EQ( result.cols, 1 );
}

// === WritableMapLayer with resolution_factor ===

TEST( MultiResolution, writableLayerDimensions )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 16, 16, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "coarse", UnknownValue, 4 ) );
  map_bag->lockForWrite()->addMap( map );

  auto layer = map->getLayer( "coarse" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), 4 );
  EXPECT_EQ( layer->cols(), 4 );
  EXPECT_DOUBLE_EQ( layer->resolution(), 0.4 );
  EXPECT_EQ( layer->resolutionFactor(), 4 );
}

TEST( MultiResolution, writableLayerDimensionsRf2 )
{
  auto map_bag = std::make_shared<MapBag>( 0.05 );
  auto map = std::make_shared<Map>( 8, 8, Vector3d::Zero(), 0.05 );
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "half_res", UnknownValue, 2 ) );
  map_bag->lockForWrite()->addMap( map );

  auto layer = map->getLayer( "half_res" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), 4 );
  EXPECT_EQ( layer->cols(), 4 );
  EXPECT_DOUBLE_EQ( layer->resolution(), 0.1 );
}

TEST( MultiResolution, maxResolutionFactor )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 16, 16, Vector3d::Zero(), 0.1 );
  map_bag->lockForWrite()->addMap( map );
  EXPECT_EQ( map->maxResolutionFactor(), 1 );

  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "coarse2", UnknownValue, 2 ) );
  EXPECT_EQ( map->maxResolutionFactor(), 2 );

  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "coarse4", UnknownValue, 4 ) );
  EXPECT_EQ( map->maxResolutionFactor(), 4 );
}

// === Index compatibility ===

TEST( MultiResolution, getValueAtBaseIndex )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 8, 8, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "coarse", UnknownValue, 4 ) );
  map_bag->lockForWrite()->addMap( map );

  // Write a value to the coarse layer
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &layer_writer = map_writer.getLayer( "coarse" );
    layer_writer( 0, 0 ) = 42.0f;
    layer_writer( 1, 0 ) = 99.0f;
  }

  auto layer = map->getLayer( "coarse" );
  // Base-resolution indices 0-3 should all map to coarse cell (0, 0)
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 0, 0 ) ), 42.0f );
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 1, 0 ) ), 42.0f );
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 3, 3 ) ), 42.0f );
  // Base-resolution indices 4-7 should map to coarse cell (1, 0)
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 4, 0 ) ), 99.0f );
  EXPECT_FLOAT_EQ( layer->getValueAt( MapIndex( 7, 0 ) ), 99.0f );
}

// === DataLayer with resolution_factor ===

TEST( MultiResolution, dataLayerWithResolutionFactor )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 8, 8, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "labels_coarse", 0, 2 ) );
  map_bag->lockForWrite()->addMap( map );

  auto layer = map->getDataLayer<int>( "labels_coarse" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), 4 );
  EXPECT_EQ( layer->cols(), 4 );
  EXPECT_DOUBLE_EQ( layer->resolution(), 0.2 );
  EXPECT_EQ( layer->resolutionFactor(), 2 );
}

TEST( MultiResolution, dataLayerIndexCompatibility )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 8, 8, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "labels", 0, 4 ) );
  map_bag->lockForWrite()->addMap( map );

  // Write to the coarse data layer
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &layer_writer = map_writer.getDataLayer<int>( "labels" );
    layer_writer( 0, 0 ) = 42;
    layer_writer( 1, 0 ) = 99;
  }

  auto layer = map->getDataLayer<int>( "labels" );
  // Base-resolution indices 0-3 map to coarse cell (0, 0)
  EXPECT_EQ( layer->getValueAt( MapIndex( 0, 0 ) ), 42 );
  EXPECT_EQ( layer->getValueAt( MapIndex( 3, 3 ) ), 42 );
  // Base-resolution indices 4-7 map to coarse cell (1, 0)
  EXPECT_EQ( layer->getValueAt( MapIndex( 4, 0 ) ), 99 );
  EXPECT_EQ( layer->getValueAt( MapIndex( 7, 0 ) ), 99 );
}

// === Resize with multi-resolution ===

TEST( MultiResolution, resizeAlignedToMaxRf )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 8, 8, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "coarse", UnknownValue, 4 ) );
  map_bag->lockForWrite()->addMap( map );

  // Resize by writing outside bounds
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    Eigen::Index row = -1;
    Eigen::Index col = 0;
    map_writer.resizeToFit( row, col, 1, 1 );
  }

  // After resize, base dimensions should be aligned to rf=4
  EXPECT_EQ( map->rows() % 4, 0 );
  EXPECT_EQ( map->cols() % 4, 0 );

  // Coarse layer dimensions should be base / 4
  auto layer = map->getLayer( "coarse" );
  EXPECT_EQ( layer->rows(), map->rows() / 4 );
  EXPECT_EQ( layer->cols(), map->cols() / 4 );
}

// === Late-added layer padding ===

TEST( MultiResolution, lateAddedLayerPadsMap )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  // 10x10 map, not aligned to rf=4
  auto map = std::make_shared<Map>( 10, 10, Vector3d::Zero(), 0.1 );
  map_bag->lockForWrite()->addMap( map );
  EXPECT_EQ( map->rows(), 10 );

  // Adding a layer with rf=4 should pad to next multiple of 4 (12)
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "coarse", UnknownValue, 4 ) );
  EXPECT_EQ( map->rows() % 4, 0 );
  EXPECT_EQ( map->cols() % 4, 0 );
  EXPECT_GE( map->rows(), 10 );

  auto layer = map->getLayer( "coarse" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), map->rows() / 4 );
  EXPECT_EQ( layer->cols(), map->cols() / 4 );
}
