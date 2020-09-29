//
// Created by stefan on 15.09.25.
//

#include <benchmark/benchmark.h>
#include <map_bag/map_bag.hpp>
#include <random>

using namespace map_bag;

static MapBag::SharedPtr createMapBag( int count_maps, const double resolution )
{
  std::mt19937 gen( 42 );
  std::uniform_real_distribution<float> pos_dis( -10.0f, 10.0 );
  std::uniform_int_distribution<Eigen::Index> size_dis( 20, 200 );
  std::exponential_distribution<float> gradient_dis( 1.5f );
  auto map_bag = std::make_shared<MapBag>( resolution, "map" );
  auto map_bag_writer = map_bag->lockForWrite();
  for ( int i = 0; i < count_maps; ++i ) {
    hector_math::Vector3d origin( pos_dis( gen ), pos_dis( gen ), pos_dis( gen ) );
    hector_math::GridMapf data( size_dis( gen ), size_dis( gen ) );
    data.setRandom();
    data += origin.z();
    float gradient_x = gradient_dis( gen );
    float gradient_y = gradient_dis( gen );
    for ( Eigen::Index r = 0; r < data.rows(); ++r ) {
      for ( Eigen::Index c = 0; c < data.cols(); ++c ) {
        data( r, c ) += gradient_x * ( r - data.rows() / 2 ) * resolution;
        data( r, c ) += gradient_y * ( c - data.cols() / 2 ) * resolution;
      }
    }
    auto map = std::make_shared<Map>( data, origin, 0.1, "map", gradient_x, gradient_y );

    map_bag_writer->addMap( map );
  }
  return map_bag;
}

static void accessValue( benchmark::State &state )
{
  MapBag::SharedPtr map_bag = createMapBag( state.range( 0 ), 0.1 );
  std::mt19937 gen( 42 );
  std::uniform_real_distribution<float> pos_dis( -10.0f, 10.0 );
  std::array<hector_math::Vector3d, 200> positions;
  for ( auto &p : positions ) {
    do {
      p = hector_math::Vector3d( pos_dis( gen ), pos_dis( gen ), pos_dis( gen ) );
    } while ( map_bag->getMapAt( p ) == nullptr );
  }
  int index = 0;
  for ( const auto &_ : state ) {

    benchmark::DoNotOptimize( map_bag->getElevationAt( positions[index] ) );
    if ( ++index == 200 )
      index = 0;
  }
}

static void accessSubmap( benchmark::State &state )
{
  MapBag::SharedPtr map_bag = createMapBag( state.range( 0 ), 0.1 );
  std::mt19937 gen( 42 );
  std::uniform_real_distribution<float> pos_dis( -10.0f, 10.0 );
  std::array<hector_math::Vector3d, 200> positions;
  for ( auto &p : positions ) {
    do {
      p = hector_math::Vector3d( pos_dis( gen ), pos_dis( gen ), pos_dis( gen ) );
    } while ( map_bag->getMapAt( p ) == nullptr );
  }
  int index = 0;
  for ( const auto &_ : state ) {

    benchmark::DoNotOptimize( map_bag->getSubMap( positions[index], 20, 20 ) );
    if ( ++index == 200 )
      index = 0;
  }
}

BENCHMARK( accessValue )->Unit( benchmark::kMicrosecond )->Arg( 125 )->Arg( 250 )->Arg( 500 )->Arg( 1000 );
BENCHMARK( accessSubmap )->Unit( benchmark::kMicrosecond )->Arg( 125 )->Arg( 250 )->Arg( 500 )->Arg( 1000 );

BENCHMARK_MAIN();
