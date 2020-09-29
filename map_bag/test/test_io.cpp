//
// Created by Stefan Fabian on 20.06.19.
//
#include "eigen_tests.h"

#include "map_bag/edit/map_bag_writer.hpp"
#include "map_bag/map_bag.hpp"
#include <map_bag/io.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>

using namespace map_bag;

TEST( MapBagIOTest, submapInBounds )
{
  auto bag = std::make_shared<MapBag>( 0.05f );

  Map::SharedPtr map1;
  hector_math::GridMap<float> elevation1( 6, 6 );
  {
    // @formatter:off
    // clang-format off
    elevation1 << 0, 1, 1, 0, 1, 0,
            1, 2, 3, 0, 0, 0,
            0, 1, 4, 1, 1, 0,
            0, 0, 3, 0, 2, 0,
            2, 2, 3, 0, 1, 0,
            2, 4, 2, 0, 1, 4;
    // clang-format on
    // @formatter:on
    hector_math::Vector2<Eigen::Index> size;
    size << elevation1.rows(), elevation1.cols();
    map1 = std::make_shared<Map>( elevation1, hector_math::Vector3d::Zero(), 0.05f,
                                  map_bag::Map::DEFAULT_FRAME, 0, 0 );
    bag->lockForWrite()->addMap( map1 );
  }

  Map::SharedPtr map2;
  auto elevation2 = hector_math::GridMap<float>( 5, 6 );
  {
    // @formatter:off
    // clang-format off
    elevation2 << 1, 2, 3, 4, 5, 6,
            7, 8, 9, 0, 1, 2,
            3, 4, 5, 6, 7, 8,
            9, 0, 1, 2, 3, 4,
            5, 6, 7, 8, 9, 0;
    // clang-format on
    // @formatter:on
    hector_math::Vector2<Eigen::Index> size;
    size << elevation2.rows(), elevation2.cols();
    map2 = std::make_shared<Map>( elevation2, hector_math::Vector3d( 0.1, 0.2, 0.3 ), 0.05f, "map",
                                  0, 0 );
    bag->lockForWrite()->addMap( map2 );
  }

  std::stringstream stream( std::ios_base::in | std::ios_base::out | std::ios_base::binary );
  io::writeToStream( *bag, stream );

  MapBag::SharedPtr loaded_bag = io::loadFromStream( stream );
  ASSERT_NE( loaded_bag, nullptr ) << "Failed to load elevation";
  ASSERT_EQ( loaded_bag->size(), 2 );
  Map::SharedPtr loaded_map1 = loaded_bag->begin()->second;
  Map::SharedPtr loaded_map2 = std::next( loaded_bag->begin() )->second;
  if ( loaded_map1->rows() != map1->rows() )
    std::swap( loaded_map1, loaded_map2 );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( loaded_map1->elevation(), elevation1, 1E-6 ) );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( loaded_map1->origin(), map1->origin(), 1E-6 ) );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( loaded_map2->elevation(), elevation2, 1E-6 ) );
  EXPECT_TRUE( EIGEN_MATRIX_NEAR( loaded_map2->origin(), map2->origin(), 1E-6 ) );
}

TEST( MapBagIOTest, framePreservedOnLoad )
{
  const std::string frame = "custom_elevation_frame";
  auto bag = std::make_shared<MapBag>( 0.05f, frame );

  hector_math::GridMap<float> elevation( 4, 4 );
  elevation.setConstant( 1.5f );
  bag->lockForWrite()->addMap(
      std::make_shared<Map>( elevation, hector_math::Vector3d::Zero(), 0.05f, frame, 0, 0 ) );

  std::stringstream stream( std::ios_base::in | std::ios_base::out | std::ios_base::binary );
  io::writeToStream( *bag, stream );

  MapBag::SharedPtr loaded_bag = io::loadFromStream( stream );
  ASSERT_NE( loaded_bag, nullptr );
  EXPECT_EQ( loaded_bag->frame(), frame );
  ASSERT_EQ( loaded_bag->size(), 1 );
  EXPECT_EQ( loaded_bag->begin()->second->frame(), frame );
}

TEST( MapBagIOTest, rejectsOversizedSubmap )
{
  auto bag = std::make_shared<MapBag>( 0.05f );
  hector_math::GridMap<float> elevation( 4, 4 );
  elevation.setZero();
  bag->lockForWrite()->addMap( std::make_shared<Map>( elevation, hector_math::Vector3d::Zero(),
                                                      0.05f, map_bag::Map::DEFAULT_FRAME, 0, 0 ) );

  std::stringstream stream( std::ios_base::in | std::ios_base::out | std::ios_base::binary );
  io::writeToStream( *bag, stream );
  std::string bytes = stream.str();

  // Corrupt the row count of the (single) submap. Layout from the start of the
  // "HMAP" marker: 4 (marker) + 12 (origin x,y,z) + 4 (w) + 12 (0,0,0) + 4
  // (gradient_x) + 4 (gradient_y) + 24 (reserved) = 64 bytes to the row count.
  const std::size_t hmap = bytes.find( "HMAP" );
  ASSERT_NE( hmap, std::string::npos );
  const std::size_t rows_offset = hmap + 64;
  ASSERT_LE( rows_offset + sizeof( uint32_t ), bytes.size() );
  const uint32_t oversized = 20'000; // > 16'384 guard
  std::memcpy( &bytes[rows_offset], &oversized, sizeof( oversized ) );

  std::stringstream corrupted( bytes, std::ios_base::in | std::ios_base::out | std::ios_base::binary );
  EXPECT_THROW( io::loadFromStream( corrupted ), std::ios_base::failure );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
