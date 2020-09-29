//
// Created by stefan on 27.08.24.
//

#include "map_bag/layers/default/obstacle_distance_layer.hpp"
#include "map_bag/map.hpp"

namespace map_bag
{

ObstacleDistanceMapLayer::ObstacleDistanceMapLayer( const Map *map, std::string name,
                                                    float obstacle_threshold,
                                                    std::string base_layer, float initial_value )
    : DerivedMapLayer( std::move( name ), map, initial_value, { base_layer } ),
      base_layer_( std::move( base_layer ) ), obstacle_threshold_( obstacle_threshold )
{
}

namespace
{
template<typename T>
constexpr T square( const T x )
{
  return x * x;
}
} // namespace

template<typename Derived>
void computeDistanceTransform1D( const Eigen::DenseBase<Derived> &f,
                                 Eigen::Array<float, Eigen::Dynamic, 1> &out, Eigen::ArrayXi &v,
                                 Eigen::Array<float, Eigen::Dynamic, 1> &z )
{
  int n = f.size();
  int k = 0;
  int v_k = 0;
  v( 0 ) = 0;
  z( 0 ) = -std::numeric_limits<float>::max();
  for ( int q = 1; q < n; ++q ) {
    const float fq = f( q ) + q * q;
    float s = ( fq - ( f( v_k ) + v_k * v_k ) ) / ( 2 * q - 2 * v_k );
    while ( s <= z( k ) ) {
      --k;
      v_k = v( k );
      s = ( fq - ( f( v_k ) + v_k * v_k ) ) / ( 2 * q - 2 * v_k );
    }
    ++k;
    v( k ) = v_k = q;
    z( k ) = s;
    z( k + 1 ) = std::numeric_limits<float>::max();
  }
  k = 0;
  for ( int q = 0; q < n; ++q ) {
    while ( z( ++k ) < q );
    --k;
    v_k = v( k );
    out( q ) = square( q - v_k ) + f( v_k );
  }
}

// Implementation of: Distance Transforms of Sampled Functions (2012, P. Felzenszwalb & D. Huttenlocher)
hector_math::BlockIndices ObstacleDistanceMapLayer::update( const hector_math::BlockIndices &block )
{
  const MapLayer::SharedPtr &layer = map()->getLayer( base_layer_ );
  const auto &base_data = layer->data();
  const Eigen::Index rows = base_data.rows();
  const Eigen::Index cols = base_data.cols();
  // We'll store the temporaries needed here to avoid unnecessary memory allocations
  using Array = Eigen::Array<float, Eigen::Dynamic, 1>;
  Array dt( std::max( rows, cols ) );
  Array z( std::max( rows, cols ) + 1 );
  Eigen::ArrayXi v( std::max( rows, cols ) );
  auto &result = backbuffer();
  for ( Eigen::Index col = 0; col < cols; ++col ) {
    for ( Eigen::Index row = 0; row < rows; ++row ) {
      const float value = base_data( row, col );
      // The algorithm is not robust against NaNs, hence we make sure all result cells are initialized to 0 or max
      result( row, col ) = !IsUnknownValue( value ) && value >= obstacle_threshold_
                               ? 0
                               : std::numeric_limits<float>::max();
    }
    computeDistanceTransform1D( result.col( col ), dt, v, z );
    result.col( col ) = dt.head( rows );
  }
  for ( Eigen::Index row = 0; row < rows; ++row ) {
    computeDistanceTransform1D( result.row( row ), dt, v, z );
    result.row( row ) = dt.head( cols ).sqrt() * this->resolution();
  }
  return hector_math::BlockIndices{ 0, 0, rows, cols };
}

hector_math::BlockIndices
ObstacleDistanceMapLayer::updateParameters( const DerivedLayerParameters &parameters )
{
  const auto &params = dynamic_cast<const ObstacleDistanceLayerParameters &>( parameters );
  obstacle_threshold_ = params.obstacle_threshold;
  return { 0, 0, rows(), cols() };
}

ObstacleDistanceMapBagLayer::ObstacleDistanceMapBagLayer( float obstacle_threshold,
                                                          std::string step_layer, std::string name,
                                                          float initial_value )
    : DerivedMapBagLayer( std::move( name ) ), base_layer_( std::move( step_layer ) ),
      obstacle_threshold_( obstacle_threshold ), initial_value_( initial_value )
{
}

LayerBase::SharedPtr ObstacleDistanceMapBagLayer::createLayer( const std::shared_ptr<const Map> &map )
{
  return std::make_shared<ObstacleDistanceMapLayer>( map.get(), name(), obstacle_threshold_,
                                                     base_layer_, initial_value_ );
}

void ObstacleDistanceMapBagLayer::updateParameters( const DerivedLayerParameters &parameters )
{
  const auto &params = dynamic_cast<const ObstacleDistanceLayerParameters &>( parameters );
  obstacle_threshold_ = params.obstacle_threshold;
}
} // namespace map_bag
