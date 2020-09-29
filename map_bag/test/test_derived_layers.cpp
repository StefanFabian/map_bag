//
// Created by Stefan Fabian on 18.02.21.
//

#include "eigen_tests.h"

#include <map_bag/layers/default/mean_filtered_layer.hpp>
#include <map_bag/layers/default/obstacle_distance_layer.hpp>
#include <map_bag/layers/default/step_layer.hpp>
#include <map_bag/map_bag.hpp>

#include <gtest/gtest.h>

using namespace hector_math;
using namespace map_bag;

TEST( PostProcessingTest, stepMap )
{
  const float NaN = UnknownValue;
  GridMap<float> map( 6, 6 );
  // clang-format off
  map << 0, 1, 1, 0, 1, 0,
         1, 2, 3, 0, 0, 0,
         0, 1, 4, 1, 1, 0,
         0, 0, 3, 0, 2, 0,
         2, 2, 3, 0, NaN, NaN,
         2, 4, 2, 0, NaN, 0;
  // clang-format on
  Vector2<Eigen::Index> size;
  size << map.rows(), map.cols();
  MapBag::SharedPtr mapbag = std::make_shared<MapBag>( 0.05 );
  auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), 0.05 );
  mapbag->lockForWrite()->addMap( entry );
  mapbag->addLayer( std::make_shared<StepMapBagLayer>( 3, "elevation", "step" ) );

  hector_math::GridMap<float> expected( 6, 6 );
  // clang-format off
  expected << 2, 2, 2, 3,   1,   1,
              1, 2, 3, 4,   1,   1,
              2, 3, 4, 3,   1,   2,
              2, 4, 3, 4,   2,   2,
              2, 2, 3, 3, NaN, NaN,
              2, 2, 2, 3, NaN, NaN;
  // clang-format on
  ASSERT_TRUE(
      EIGEN_MATRIX_EQUAL( mapbag->getMap( entry->id() )->getLayer( "step" )->data(), expected ) );

  /// === Test Resize Change ===
  Eigen::Index row = 0;
  Eigen::Index col = 0;
  {
    MapBagWriter::UniquePtr writer = mapbag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( entry );
    map_writer.resizeToFit( row, col, 8, 6 );
    map_writer.getLayer( "elevation" ).row( 6 ) << 1, 1, 0, 2, NaN, NaN;
    map_writer.getLayer( "elevation" ).row( 7 ) << 2, 4, 2, 0, 1, 2;
  }
  expected = GridMap<float>( 8, 6 );
  // clang-format off
  expected << 2, 2, 2, 3,   1,   1,
              1, 2, 3, 4,   1,   1,
              2, 3, 4, 3,   1,   2,
              2, 4, 3, 4,   2,   2,
              2, 2, 3, 3, NaN, NaN,
              2, 4, 2, 3, NaN, NaN,
              3, 3, 4, 2, NaN, NaN,
              2, 4, 2, 2,   1,   1;
  // clang-format on
  ASSERT_TRUE(
      EIGEN_MATRIX_EQUAL( mapbag->getMap( entry->id() )->getLayer( "step" )->data(), expected ) );

  /// === Test Change Parameters ===
  mapbag->lockForWrite()->updateDerivedLayerParameters( "step", StepLayerParameters( 5 ) );

  // clang-format off
  expected << 4, 3, 3, 4,   3,   1,
              3, 2, 3, 4,   4,   2,
              4, 3, 4, 3,   3,   2,
              4, 4, 3, 4,   2,   2,
              2, 2, 3, 4, NaN, NaN,
              2, 4, 2, 4, NaN,   2,
              3, 3, 4, 2, NaN, NaN,
              2, 4, 2, 4,   1,   2;
  // clang-format on
  ASSERT_TRUE(
      EIGEN_MATRIX_EQUAL( mapbag->getMap( entry->id() )->getLayer( "step" )->data(), expected ) );
}

TEST( PostProcessingTest, meanMap )
{
  const float NaN = UnknownValue;
  GridMap<float> map( 6, 6 );
  // clang-format off
  map << 0,  7, 13,   3,   6,  0,
         1, 12,  6,  20, NaN, 23,
         0, 11,  4,  32,   4,  0,
         6,  1, 13,   0,  21,  0,
         2, 27,  8, NaN,  18, 17,
         5,  5, 23,   3,   2,  7;
  // clang-format on
  Vector2<Eigen::Index> size;
  size << map.rows(), map.cols();
  auto mapbag = std::make_shared<MapBag>( 0.05 );
  auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), 0.05 );
  mapbag->lockForWrite()->addMap( entry );
  mapbag->addLayer( std::make_shared<MeanFilteredMapBagLayer>( 3, "elevation", "mean" ) );

  hector_math::GridMap<float> expected( 6, 6 );
  // clang-format off
  expected << 5,      6.5,   10.167,  9.6, 10.4,  9.667,
              5.167,  6,     12,     11,   11,    6.6,
              5.167,  6,     11,     12.5, 12.5,  9.6,
              7.833,  8,     12,     12.5, 11.5, 10,
              7.667, 10,     10,     11,    8.5, 10.833,
              9.75,  11.667, 13.2,   10.8,  9.4, 11;
  // clang-format on
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( entry->getLayer( "mean" )->data(), expected, 1E-2 ) );

  /// === Test Resize Change ===
  Eigen::Index row = 0;
  Eigen::Index col = 0;
  {
    MapBagWriter::UniquePtr writer = mapbag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( entry );
    map_writer.resizeToFit( row, col, 8, 6 );
    map_writer.getLayer( "elevation" ).row( 6 ) << 7, 4, 0, 2, 4, 3;
    map_writer.getLayer( "elevation" ).row( 7 ) << 2, 6, 2, 0, NaN, 7;
  }
  expected = GridMap<float>( 8, 6 );
  // clang-format off
  expected << 5,      6.5,   10.167,  9.6, 10.4,  9.667,
              5.167,  6,     12,     11,   11,    6.6,
              5.167,  6,     11,     12.5, 12.5,  9.6,
              7.833,  8,     12,     12.5, 11.5, 10,
              7.667, 10,     10,     11,    8.5, 10.833,
              8.333,  9,      9,      7.5,  7,    8.5,
              4.833,  6,      5,      4.5,  3.5,  4.6,
              4.75,   3.5,    2.333,  1.6,  3.2,  4.667;
  // clang-format on
  ASSERT_TRUE( EIGEN_MATRIX_NEAR( entry->getLayer( "mean" )->data(), expected, 1E-2 ) )
      << entry->elevation();
}

TEST( PostProcessingTest, updateDerivedLayerParametersWithRemovedMapInSameScope )
{
  // Regression: updateDerivedLayerParameters iterates every committed map and opens a writer for
  // it. A map removed (or merged, which queues its source for removal) in the same writer scope
  // must be skipped instead of throwing from getWriterForMap.
  GridMap<float> map( 6, 6 );
  map.setZero();
  MapBag::SharedPtr mapbag = std::make_shared<MapBag>( 0.05 );
  auto keep = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), 0.05 );
  auto drop = std::make_shared<Map>( map, hector_math::Vector3d( 100, 100, 0 ), 0.05 );
  {
    auto writer = mapbag->lockForWrite();
    writer->addMap( keep );
    writer->addMap( drop );
  }
  mapbag->addLayer( std::make_shared<StepMapBagLayer>( 3, "elevation", "step" ) );

  auto writer = mapbag->lockForWrite();
  writer->removeMap( drop->id() );
  EXPECT_NO_THROW( writer->updateDerivedLayerParameters( "step", StepLayerParameters( 5 ) ) );
}

TEST( PostProcessingTest, twoLevelChainNotStaleAfterResize )
{
  // Regression: the derived-layer update queue must be a true topological order. A 2-level chain
  // elevation -> step -> mean(step) means "mean_step" depends on "step" but only transitively to
  // "elevation". On a resize every layer is queued; if the queue is not correctly ordered,
  // "mean_step" can recompute against the stale (not-yet-updated) "step", leaving it inconsistent.
  const float NaN = UnknownValue;
  GridMap<float> map( 6, 6 );
  // clang-format off
  map << 0, 1, 1, 0, 1, 0,
         1, 2, 3, 0, 0, 0,
         0, 1, 4, 1, 1, 0,
         0, 0, 3, 0, 2, 0,
         2, 2, 3, 0, NaN, NaN,
         2, 4, 2, 0, NaN, 0;
  // clang-format on
  MapBag::SharedPtr mapbag = std::make_shared<MapBag>( 0.05 );
  auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), 0.05 );
  mapbag->lockForWrite()->addMap( entry );
  mapbag->addLayer( std::make_shared<StepMapBagLayer>( 3, "elevation", "step" ) );
  mapbag->addLayer( std::make_shared<MeanFilteredMapBagLayer>( 3, "step", "mean_step" ) );

  // Trigger a resize, which queues all layers for a full update.
  {
    MapBagWriter::UniquePtr writer = mapbag->lockForWrite();
    auto &map_writer = writer->getWriterForMap( entry );
    Eigen::Index row = 0;
    Eigen::Index col = 0;
    map_writer.resizeToFit( row, col, 8, 6 );
    map_writer.getLayer( "elevation" ).row( 6 ) << 1, 1, 0, 2, NaN, NaN;
    map_writer.getLayer( "elevation" ).row( 7 ) << 2, 4, 2, 0, 1, 2;
  }

  // The chain result computed during the resize.
  GridMap<float> chained = mapbag->getMap( entry->id() )->getLayer( "mean_step" )->data();

  // Ground truth: force a fresh recompute of "mean_step" from the (correct) "step" layer. "step"
  // depends only on "elevation" and is never stale, so this reflects the fully-updated chain.
  mapbag->lockForWrite()->updateDerivedLayerParameters( "mean_step",
                                                        MeanFilteredLayerParameters( 3 ) );
  GridMap<float> fresh = mapbag->getMap( entry->id() )->getLayer( "mean_step" )->data();

  ASSERT_TRUE( EIGEN_MATRIX_NEAR( chained, fresh, 1E-4 ) ) << "chain (stale?):\n"
                                                           << chained << "\nfresh recompute:\n"
                                                           << fresh;
}

TEST( PostProcessingTest, missingDependencyThrowsInsteadOfSegfaulting )
{
  // Regression: a derived layer resolves its dependencies by name in its first update(), which
  // Map::_addLayer triggers. A dependency that does not exist used to yield a null layer pointer
  // that was dereferenced right away (segfault). Adding the layer has to fail with a clear error
  // and must not leave the layer behind.
  GridMap<float> map( 6, 6 );
  map.setZero();
  MapBag::SharedPtr mapbag = std::make_shared<MapBag>( 0.05 );
  auto entry = std::make_shared<Map>( map, hector_math::Vector3d::Zero(), 0.05 );
  mapbag->lockForWrite()->addMap( entry );

  EXPECT_THROW( mapbag->addLayer( std::make_shared<StepMapBagLayer>( 3, "does_not_exist", "step" ) ),
                std::range_error );
  EXPECT_FALSE( mapbag->getMap( entry->id() )->hasLayer( "step" ) );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
