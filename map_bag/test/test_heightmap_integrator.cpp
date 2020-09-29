//
// Created by Stefan Fabian on 28.12.20.
//
#include "eigen_tests.h"

#include <gtest/gtest.h>
#include <map_bag/edit/map_bag_writer.hpp>
#include <map_bag/integrators/heightmap_integrator.hpp>

using namespace map_bag;
using namespace hector_math;

TEST( HeightmapIntegratorTest, extendingMap )
{
  const float NaN = UnknownValue;

  // TestCase 1 Integrator Mode ALL
  // Create map bag with initial elevation spanning from [0, 0] to [8, 6]
  auto map_bag = std::make_shared<MapBag>(
      /* resolution */ 1, Vector2<Eigen::Index>( 8, 6 ), Vector3d( 4, 3, 0 ) );
  Map::SharedPtr map = map_bag->begin()->second;
  map_bag->lockForWrite()->getWriterForMap( map ).getLayer( "elevation" ).map().fill( 1 );
  GridMap<float> expectedMap = GridMapf::Constant( map->rows(), map->cols(), 1 );
  ASSERT_TRUE( EIGEN_VECTOR_EQUAL( map->origin(), Vector3d( 4, 3, 0 ) ) )
      << "Map origin was moved. Test cases are invalid.";
  ASSERT_TRUE( EIGEN_ARRAY_EQUAL( map->elevation(), expectedMap ) );
  // update parts of elevation
  integrators::HeightmapIntegratorSettings settings;
  settings.force_single_map = true;
  integrators::HeightmapIntegrator heightmapIntegrator( map_bag, settings );
  GridMap<float> mapToBeIntegrated = GridMapf::Constant( 6, 4, 2 );
  auto heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( 3, 2 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::All );
  // integrate map, such that original elevation must be extended
  // Original elevation goes from [0, 0] to [8, 6], integrated spans [3, 2] to [9, 6]
  mapToBeIntegrated = GridMap<float>::Constant( 6, 4, 3 );
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( 6, 4 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::All );

  ASSERT_TRUE( 9 <= map->rows() && map->rows() <= 16 ) << "elevation->rows_ = " << map->rows();
  ASSERT_TRUE( 6 <= map->cols() && map->cols() <= 16 ) << "elevation->cols_ = " << map->cols();
  // Compare layers
  expectedMap = GridMap<float>::Constant( map->rows(), map->cols(), UnknownValue );
  hector_math::BlockIndices indices = math::blockCoordinatesToIndices(
      map->origin2D(), map->rows(), map->cols(), { 0, 0 }, { 9, 6 }, 1 );
  ASSERT_EQ( indices.rows, 9 );
  ASSERT_EQ( indices.cols, 6 );
  // @formatter:off
  // clang-format off
  expectedMap.block<9, 6>( indices.x0, indices.y0 ) <<
     2,   2,  2, 2, 1, 1,
     2,   2,  2, 2, 1, 1,
     2,   2,  2, 2, 1, 1,
     2,   2,  3, 3, 3, 3,
     2,   2,  3, 3, 3, 3,
     2,   2,  3, 3, 3, 3,
     1,   1,  3, 3, 3, 3,
     1,   1,  3, 3, 3, 3,
    NaN, NaN, 3, 3, 3, 3;
  // clang-format on
  // @formatter:on
  EXPECT_TRUE( EIGEN_ARRAY_NEAR( map->elevation(), expectedMap, 1e-6 ) );
}

TEST( HeightmapIntegratorTest, negativeIndices )
{
  const float NaN = UnknownValue;
  // ====================================================================================
  // Test Case 2 Integrator Mode Source Known + negative Indices due to origin at (0.5,0.5,0)
  // ====================================================================================
  auto map_bag =
      std::make_shared<MapBag>( 1, Vector2<Eigen::Index>( 5, 5 ), Vector3d( 0.5, 0.5, 0 ) );
  Map::SharedPtr map = map_bag->begin()->second;
  ASSERT_TRUE( EIGEN_VECTOR_EQUAL( map->origin(), Vector3d( 0.5, 0.5, 0 ) ) )
      << "Map origin was moved. Test cases are invalid.";
  // update parts of elevation,
  integrators::HeightmapIntegratorSettings settings;
  settings.force_single_map = true;
  integrators::HeightmapIntegrator heightmapIntegrator( map_bag, settings );
  auto mapToBeIntegrated = GridMap<float>( 4, 4 );
  // @formatter:off
  // clang-format off
  mapToBeIntegrated << NaN, 1,    1,   NaN,
                       1,  NaN,   1,   NaN,
                       1,   1,   NaN,   1,
                       1,   1,    1,    1;
  // clang-format on
  // @formatter:on
  auto heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( 0, 0 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::SourceKnown );
  auto expectedMap = GridMap<float>( 5, 5 ); // test intermediate step 1
  // clang-format off
  // @formatter:off
  expectedMap << NaN,  1,   1,  NaN, NaN,
                1,  NaN,  1,  NaN, NaN,
                1,   1,  NaN,  1,  NaN,
                1,   1,   1,   1,  NaN,
               NaN, NaN, NaN, NaN, NaN;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_ARRAY_NEAR( map->elevation(), expectedMap, 1e-6 ) );
  mapToBeIntegrated = GridMap<float>( 2, 2 );
  // clang-format off
  // @formatter:off
  mapToBeIntegrated << 2, 2,
                      NaN,2;
  // @formatter:on
  // clang-format on
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( -1, 1 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::SourceKnown );
  expectedMap = GridMap<float>( 5, 5 ); // test intermediate step 2
  // clang-format off
  // @formatter:off
  expectedMap << NaN,  1,   2,   2,  NaN,
                1,  NaN,  1,   2,  NaN,
                1,   1,  NaN,  1,  NaN,
                1,   1,   1,   1,  NaN,
               NaN, NaN, NaN, NaN, NaN;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_ARRAY_NEAR( map->elevation(), expectedMap, 1e-6 ) );

  // integrate map, such that original elevation must be extended
  mapToBeIntegrated = GridMap<float>( 3, 3 );
  // clang-format off
  // @formatter:off
  mapToBeIntegrated << 3,  3, NaN,
                       3, NaN, 3,
                      NaN, 3,  3;
  // @formatter:on
  // clang-format on
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( 1, 1 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::SourceKnown );
  // compare layers
  expectedMap = GridMap<float>( 5, 5 );
  // clang-format off
  // @formatter:off
  expectedMap << NaN,  1,  2,  2, NaN,
                1,  NaN, 1,  2, NaN,
                1,   1,  3,  3, NaN,
                1,   1,  3,  1,  3,
                NaN,NaN,NaN, 3,  3;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_ARRAY_NEAR( map->elevation(), expectedMap, 1e-6 ) );
}

TEST( HeightmapIntegratorTest, targetUnknown )
{
  const float NaN = UnknownValue;
  // ======================================================================================
  // Test Case 3 Integrator Mode Target unknown + negative Indices due to origin at (0.5,0.5,0)
  // ======================================================================================
  auto map_bag =
      std::make_shared<MapBag>( 1, Vector2<Eigen::Index>( 5, 5 ), Vector3d( 0.5, 0.5, 0 ) );
  Map::SharedPtr map = map_bag->begin()->second;
  ASSERT_TRUE( EIGEN_VECTOR_EQUAL( map->origin(), Vector3d( 0.5, 0.5, 0 ) ) )
      << "Map origin was moved. Test cases are invalid.";
  // Map spans from [-2, -2] to [3, 3]
  integrators::HeightmapIntegratorSettings settings;
  settings.force_single_map = true;
  auto heightmapIntegrator = integrators::HeightmapIntegrator( map_bag, settings );
  auto mapToBeIntegrated = GridMap<float>( 4, 4 );
  // @formatter:off
  // clang-format off
  mapToBeIntegrated << NaN, 1,  1, NaN,
                        1, NaN, 1, NaN,
                        1,  1, NaN, 1,
                        1,  1,  1,  1;
  // clang-format on
  // @formatter:on
  // Integrate first map from [-2, -2] to [2, 2]
  auto heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( 0, 0 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::All );
  // update parts of elevation

  mapToBeIntegrated = GridMap<float>( 2, 2 );
  // @formatter:off
  // clang-format off
  mapToBeIntegrated << 2, 2,
                      NaN,2;
  // clang-format on
  // @formatter:on
  // Integrate second map from [-2, 0] to [0, 2]
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( -1, 1 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::TargetUnknown );
  auto expectedMap = GridMap<float>( 5, 5 ); // test intermediate step
  // clang-format off
  // @formatter:off
  expectedMap << NaN,  1,   1,  2, NaN,
                1,  NaN,  1,  2, NaN,
                1,   1,  NaN, 1, NaN,
                1,   1,   1,  1, NaN,
               NaN, NaN, NaN,NaN,NaN;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_ARRAY_NEAR( map->elevation(), expectedMap, 1e-6 ) );
  // integrate map, such that original elevation must be extended
  mapToBeIntegrated = GridMap<float>( 3, 3 );
  // @formatter:off
  // clang-format off
  mapToBeIntegrated << 3,  3, NaN,
                       3,  3,  3,
                      NaN, 3,  3;
  // clang-format on
  // @formatter:on
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( 1.5, 1.5 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::TargetUnknown );
  // compare layers
  expectedMap = GridMap<float>( 5, 5 );
  // clang-format off
  // @formatter:off
  expectedMap <<NaN,  1,   1,  2, NaN,
               1,  NaN,  1,  2, NaN,
               1,   1,   3,  1, NaN,
               1,   1,   1,  1,  3,
              NaN, NaN, NaN, 3,  3;
  // @formatter:on
  // clang-format on
  EXPECT_TRUE( EIGEN_ARRAY_NEAR( map->elevation(), expectedMap, 1e-6 ) );

  // Test Case different resolutions
  // (integration of layers with different resolution not yet implemented -> no elevation is integrated
  map_bag = std::make_shared<MapBag>( 1 );
  heightmapIntegrator = integrators::HeightmapIntegrator( map_bag, settings );
  mapToBeIntegrated = GridMap<float>( 1, 2 );
  mapToBeIntegrated << 2, 2;
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 0.5, Vector2d( -0.5, 2 ), "" );
  EXPECT_THROW(
      heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::SourceKnown ),
      ResolutionError );
  EXPECT_TRUE( map_bag->empty() ); // nothing integrated, hence the map_bag is still empty

  // Test Case Map Bag empty -> generatedMap only consists of integrated heightmap
  map_bag = std::make_shared<MapBag>( /* resolution */ 1 );
  heightmapIntegrator = integrators::HeightmapIntegrator( map_bag, settings );
  mapToBeIntegrated = GridMap<float>( 2, 2 );
  mapToBeIntegrated << 1, 2, 3, 4;
  heightmap = std::make_shared<Heightmap>( mapToBeIntegrated, 1, Vector2d( -1, 0 ), "" );
  heightmapIntegrator.integrate( heightmap, integrators::HeightmapIntegrator::SourceKnown );
  expectedMap = GridMap<float>( 2, 2 );
  expectedMap << 1, 2, 3, 4;

  map = map_bag->begin()->second;
  BlockIndices index = math::blockCoordinatesToIndices( map->origin2D(), map->rows(), map->cols(),
                                                        Vector2d( -1, 0 ), 2, 2, 1 );
  EXPECT_TRUE( EIGEN_ARRAY_NEAR(
      map->elevation().block( index.x0, index.y0, index.rows, index.cols ), expectedMap, 1e-6 ) );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
