//
// Created by stefan on 16.02.26.
//

#include "map_bag/edit/map_bag_writer.hpp"
#include "map_bag/layers/derived_data_layer.hpp"
#include "map_bag/layers/writable_data_layer.hpp"
#include "map_bag/map_bag.hpp"

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

struct TerrainInfo {
  uint8_t classification = 0;
  float confidence = 0.0f;

  bool operator==( const TerrainInfo &other ) const
  {
    return classification == other.classification && confidence == other.confidence;
  }
};

// === WritableDataLayer Tests ===

TEST( DataLayerTest, createAndReadWritableDataLayer )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 4, 4, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "labels", 1401 ) );
  map_bag->lockForWrite()->addMap( map );

  // Verify layer exists
  ASSERT_TRUE( map->hasLayer( "labels" ) );
  auto layer = map->getDataLayer<int>( "labels" );
  ASSERT_NE( layer, nullptr );
  EXPECT_EQ( layer->rows(), 4 );
  EXPECT_EQ( layer->cols(), 4 );

  // All cells should have initial value
  for ( Eigen::Index r = 0; r < 4; ++r ) {
    for ( Eigen::Index c = 0; c < 4; ++c ) { EXPECT_EQ( ( *layer )( r, c ), 1401 ); }
  }
}

TEST( DataLayerTest, writeAndReadValues )
{
  auto map_bag = std::make_shared<MapBag>( 0.1 );
  auto map = std::make_shared<Map>( 4, 4, Vector3d::Zero(), 0.1 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<TerrainInfo>>( "terrain" ) );
  map_bag->lockForWrite()->addMap( map );

  // Write values
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &terrain_writer = map_writer.getDataLayer<TerrainInfo>( "terrain" );
    terrain_writer( 0, 0 ) = TerrainInfo{ 1, 0.9f };
    terrain_writer( 1, 2 ) = TerrainInfo{ 3, 0.5f };
    terrain_writer( MapIndex( 3, 3 ) ) = TerrainInfo{ 2, 0.8f };
  }

  // Read back
  auto layer = map->getDataLayer<TerrainInfo>( "terrain" );
  EXPECT_EQ( ( *layer )( 0, 0 ), ( TerrainInfo{ 1, 0.9f } ) );
  EXPECT_EQ( ( *layer )( 1, 2 ), ( TerrainInfo{ 3, 0.5f } ) );
  EXPECT_EQ( ( *layer )( 3, 3 ), ( TerrainInfo{ 2, 0.8f } ) );
  // Untouched cell should have default value
  EXPECT_EQ( ( *layer )( 2, 2 ), ( TerrainInfo{} ) );
}

TEST( DataLayerTest, getValueAtLocation )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  auto map = std::make_shared<Map>( 4, 4, Vector3d::Zero(), 1.0 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "data", -1 ) );
  map_bag->lockForWrite()->addMap( map );

  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &data_writer = map_writer.getDataLayer<int>( "data" );
    data_writer( 2, 2 ) = 42;
  }

  auto layer = map->getDataLayer<int>( "data" );
  // Get value at index
  EXPECT_EQ( layer->getValueAt( MapIndex( 2, 2 ) ), 42 );
  EXPECT_EQ( layer->getValueAt( MapIndex( 0, 0 ) ), -1 );
}

TEST( DataLayerTest, resizePreservesData )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  auto map = std::make_shared<Map>( 4, 4, Vector3d::Zero(), 1.0 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "data", 0 ) );
  map_bag->lockForWrite()->addMap( map );

  // Write some values
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &data_writer = map_writer.getDataLayer<int>( "data" );
    data_writer( 1, 1 ) = 10;
    data_writer( 2, 2 ) = 20;
  }

  // Resize the map (resizeToFit modifies row/col to be the new indices after resize)
  Eigen::Index row = -2;
  Eigen::Index col = -2;
  // The offset will be 2 in each direction, so old (1,1) -> (3,3), old (2,2) -> (4,4)
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    map_writer.resizeToFit( row, col, 8, 8 );
    // row and col are now 0 after offset adjustment
    EXPECT_EQ( row, 0 );
    EXPECT_EQ( col, 0 );
    // Write into the new space
    auto &data_writer = map_writer.getDataLayer<int>( "data" );
    data_writer( 0, 0 ) = 99;
  }

  auto layer = map->getDataLayer<int>( "data" );
  EXPECT_GE( layer->rows(), 6 );
  EXPECT_GE( layer->cols(), 6 );
  // Original data should be preserved (shifted by the offset of 2)
  EXPECT_EQ( ( *layer )( 3, 3 ), 10 );
  EXPECT_EQ( ( *layer )( 4, 4 ), 20 );
  // Newly written value
  EXPECT_EQ( ( *layer )( 0, 0 ), 99 );
}

TEST( DataLayerTest, customStructLayer )
{
  struct Color {
    uint8_t r = 0, g = 0, b = 0;

    bool operator==( const Color &other ) const
    {
      return r == other.r && g == other.g && b == other.b;
    }
  };

  auto map_bag = std::make_shared<MapBag>( 0.5 );
  auto map = std::make_shared<Map>( 3, 3, Vector3d::Zero(), 0.5 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<Color>>( "color" ) );
  map_bag->lockForWrite()->addMap( map );

  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    auto &color_writer = map_writer.getDataLayer<Color>( "color" );
    color_writer( 0, 0 ) = Color{ 255, 0, 0 };
    color_writer( 1, 1 ) = Color{ 0, 255, 0 };
    color_writer( 2, 2 ) = Color{ 0, 0, 255 };
  }

  auto layer = map->getDataLayer<Color>( "color" );
  EXPECT_EQ( ( *layer )( 0, 0 ), ( Color{ 255, 0, 0 } ) );
  EXPECT_EQ( ( *layer )( 1, 1 ), ( Color{ 0, 255, 0 } ) );
  EXPECT_EQ( ( *layer )( 2, 2 ), ( Color{ 0, 0, 255 } ) );
  EXPECT_EQ( ( *layer )( 0, 1 ), ( Color{} ) );
}

// === DerivedDataLayer Tests ===

class ClassificationLayer : public DerivedDataLayer<int>
{
public:
  ClassificationLayer( const Map *map, float threshold )
      : DerivedDataLayer<int>( "classification", map, 0, { "elevation" } ), threshold_( threshold )
  {
  }

  hector_math::BlockIndices update( const hector_math::BlockIndices &block ) override
  {
    const auto &elev = map()->getLayer( "elevation" );
    Eigen::Index xend = std::min( block.x0 + block.rows, backbuffer().rows() );
    Eigen::Index yend = std::min( block.y0 + block.cols, backbuffer().cols() );
    const Eigen::Index cols = backbuffer().cols();
    for ( Eigen::Index r = block.x0; r < xend; ++r ) {
      for ( Eigen::Index c = block.y0; c < yend; ++c ) {
        float elevation = elev->data()( r, c );
        if ( IsUnknownValue( elevation ) ) {
          backbuffer()( r, c ) = -1;
        } else if ( elevation > threshold_ ) {
          backbuffer()( r, c ) = 1;
        } else {
          backbuffer()( r, c ) = 0;
        }
      }
    }
    return block;
  }

private:
  float threshold_;
};

class ClassificationBagLayer : public DerivedDataBagLayer<int>
{
public:
  ClassificationBagLayer( float threshold )
      : DerivedDataBagLayer<int>( "classification" ), threshold_( threshold )
  {
  }

  LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) override
  {
    return std::make_shared<ClassificationLayer>( map.get(), threshold_ );
  }

private:
  float threshold_;
};

TEST( DataLayerTest, derivedDataLayer )
{
  GridMap<float> grid( 3, 3 );
  // clang-format off
  grid << 0.1f, 0.5f, 1.0f,
          0.2f, 0.8f, 0.3f,
          UnknownValue, 0.6f, 0.4f;
  // clang-format on
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  map_bag->addLayer( std::make_shared<ClassificationBagLayer>( 0.5f ) );
  auto map = std::make_shared<Map>( grid, Vector3d::Zero(), 1.0 );
  map_bag->lockForWrite()->addMap( map );

  auto layer = map->getDataLayer<int>( "classification" );
  ASSERT_NE( layer, nullptr );
  // 0.1 <= 0.5 -> 0
  EXPECT_EQ( ( *layer )( 0, 0 ), 0 );
  // 0.5 <= 0.5 -> 0
  EXPECT_EQ( ( *layer )( 0, 1 ), 0 );
  // 1.0 > 0.5 -> 1
  EXPECT_EQ( ( *layer )( 0, 2 ), 1 );
  // 0.8 > 0.5 -> 1
  EXPECT_EQ( ( *layer )( 1, 1 ), 1 );
  // NaN -> -1
  EXPECT_EQ( ( *layer )( 2, 0 ), -1 );
  // 0.6 > 0.5 -> 1
  EXPECT_EQ( ( *layer )( 2, 1 ), 1 );
}

TEST( DataLayerTest, derivedDataLayerUpdatesOnElevationChange )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  map_bag->addLayer( std::make_shared<ClassificationBagLayer>( 0.5f ) );
  auto map = std::make_shared<Map>( 3, 3, Vector3d::Zero(), 1.0 );
  map_bag->lockForWrite()->addMap( map );

  // Initially all unknown -> -1
  auto layer = map->getDataLayer<int>( "classification" );
  EXPECT_EQ( ( *layer )( 1, 1 ), -1 );

  // Write elevation > threshold
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    map_writer.getLayer( "elevation" )( 1, 1 ) = 1.0f;
  }

  // Classification should have updated
  EXPECT_EQ( ( *layer )( 1, 1 ), 1 );

  // Write elevation <= threshold
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    map_writer.getLayer( "elevation" )( 1, 1 ) = 0.3f;
  }

  EXPECT_EQ( ( *layer )( 1, 1 ), 0 );
}

// === Coexistence Tests ===

TEST( DataLayerTest, floatAndDataLayersCoexist )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "labels", 0 ) );
  map_bag->addLayer( std::make_shared<WritableMapBagLayer>( "custom_float", 0.0f ) );
  auto map = std::make_shared<Map>( 3, 3, Vector3d::Zero(), 1.0 );
  map_bag->lockForWrite()->addMap( map );

  // Both layers should exist
  ASSERT_TRUE( map->hasLayer( "elevation" ) );
  ASSERT_TRUE( map->hasLayer( "labels" ) );
  ASSERT_TRUE( map->hasLayer( "custom_float" ) );

  // getLayer returns float layers
  ASSERT_NE( map->getLayer( "elevation" ), nullptr );
  ASSERT_NE( map->getLayer( "custom_float" ), nullptr );
  // getLayer returns nullptr for data layers (they're not MapLayer)
  ASSERT_EQ( map->getLayer( "labels" ), nullptr );

  // getDataLayer<int> works for data layers
  ASSERT_NE( map->getDataLayer<int>( "labels" ), nullptr );
  // getDataLayer<int> returns nullptr for float layers
  ASSERT_EQ( map->getDataLayer<int>( "elevation" ), nullptr );

  // Write to both types
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    map_writer.getLayer( "elevation" )( 0, 0 ) = 1.5f;
    map_writer.getLayer( "custom_float" )( 0, 0 ) = 2.5f;
    map_writer.getDataLayer<int>( "labels" )( 0, 0 ) = 42;
  }

  EXPECT_EQ( map->getElevationAt( MapIndex( 0, 0 ) ), 1.5f );
  EXPECT_EQ( map->getLayer( "custom_float" )->getValueAt( MapIndex( 0, 0 ) ), 2.5f );
  EXPECT_EQ( ( *map->getDataLayer<int>( "labels" ) )( 0, 0 ), 42 );
}

TEST( DataLayerTest, memoryUsage )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "data", 0 ) );
  auto map = std::make_shared<Map>( 10, 10, Vector3d::Zero(), 1.0 );
  map_bag->lockForWrite()->addMap( map );

  auto layer = map->getDataLayer<int>( "data" );
  size_t mem = layer->getMemoryUsage();
  // Should be at least the size of the two vectors (data + backbuffer)
  EXPECT_GE( mem, 2 * 100 * sizeof( int ) );
}

TEST( DataLayerTest, backbufferIsolation )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  map_bag->addLayer( std::make_shared<WritableDataBagLayer<int>>( "data", 0 ) );
  auto map = std::make_shared<Map>( 3, 3, Vector3d::Zero(), 1.0 );
  map_bag->lockForWrite()->addMap( map );

  auto layer = map->getDataLayer<int>( "data" );
  EXPECT_EQ( ( *layer )( 1, 1 ), 0 );

  // Start writing but don't finish
  auto writer = map_bag->lockForWrite();
  auto &map_writer = writer->getWriterForMap( map );
  auto &data_writer = map_writer.getDataLayer<int>( "data" );
  data_writer( 1, 1 ) = 99;

  // The published data should still be 0 (changes are in backbuffer)
  EXPECT_EQ( ( *layer )( 1, 1 ), 0 );
}

TEST( DataLayerTest, derivedDataLayerResizePreservesComputation )
{
  auto map_bag = std::make_shared<MapBag>( 1.0 );
  map_bag->addLayer( std::make_shared<ClassificationBagLayer>( 0.5f ) );
  auto map = std::make_shared<Map>( 3, 3, Vector3d::Zero(), 1.0 );
  map_bag->lockForWrite()->addMap( map );

  // Write some elevation values
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    map_writer.getLayer( "elevation" )( 1, 1 ) = 1.0f; // > 0.5 -> class 1
    map_writer.getLayer( "elevation" )( 0, 0 ) = 0.2f; // <= 0.5 -> class 0
  }

  auto layer = map->getDataLayer<int>( "classification" );
  EXPECT_EQ( ( *layer )( 1, 1 ), 1 );
  EXPECT_EQ( ( *layer )( 0, 0 ), 0 );

  // Resize the map
  Eigen::Index row = -2;
  Eigen::Index col = -2;
  {
    auto writer = map_bag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( map );
    map_writer.resizeToFit( row, col, 7, 7 );
    // Write an elevation value in the newly expanded area
    map_writer.getLayer( "elevation" )( 0, 0 ) = 0.8f; // > 0.5 -> class 1
  }

  // The derived layer should have been recomputed after resize
  layer = map->getDataLayer<int>( "classification" );
  EXPECT_GE( layer->rows(), 5 );
  EXPECT_GE( layer->cols(), 5 );
  // Old values should be preserved at shifted positions (offset of 2)
  EXPECT_EQ( ( *layer )( 3, 3 ), 1 ); // was (1,1)
  EXPECT_EQ( ( *layer )( 2, 2 ), 0 ); // was (0,0)
  // New value should be computed
  EXPECT_EQ( ( *layer )( 0, 0 ), 1 ); // newly written 0.8 > 0.5
}
