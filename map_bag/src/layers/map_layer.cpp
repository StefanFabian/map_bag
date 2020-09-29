#include "map_bag/layers/map_layer.hpp"
#include "map_bag/_internal/exceptions.hpp"
#include "map_bag/_internal/map_layer_writer.hpp"
#include "map_bag/map.hpp"
#include "map_bag/math/index.hpp"

namespace map_bag
{

MapLayer::MapLayer( const Map *map, std::string name, const hector_math::GridMapf &data,
                    float initial_value, LayerType type )
    : LayerBase( map, std::move( name ), type ), initial_value_( initial_value ), data_( data )
{
  back_buffer_ = data_;
}

MapLayer::MapLayer( const Map *map, std::string name, const hector_math::GridMapf &data,
                    float initial_value, int resolution_factor, LayerType type )
    : LayerBase( map, std::move( name ), resolution_factor, type ), initial_value_( initial_value ),
      data_( data )
{
  back_buffer_ = data_;
}

float MapLayer::getValueAt( const MapIndex &index ) const
{
  const int rf = resolutionFactor();
  const Eigen::Index layer_row = index.row / rf;
  const Eigen::Index layer_col = index.col / rf;
  assert( layer_row >= 0 && layer_col >= 0 && layer_row < data_.rows() && layer_col < data_.cols() );
  return data_( layer_row, layer_col );
}

float MapLayer::getValueAt( const hector_math::Vector2d &location ) const
{
  MapIndex index;
  if ( !map()->getIndexAt( location, index ) )
    return UnknownValue;
  return getValueAt( index );
}

float MapLayer::getValueAt( const hector_math::Vector3d &location ) const
{
  return getValueAt( hector_math::Vector2d( location.template topRows<2>() ) );
}

float MapLayer::interpolateValueAt( const MapRealIndex &index, InterpolationMethod method ) const
{
  switch ( method ) {
  case InterpolationMethod::Bilinear:
    return interpolation::bilinear( this->data_, index );
  default:
    throw std::invalid_argument( "Unknown interpolation method in Map::interpolateElevationAt: " +
                                 std::to_string( static_cast<int>( method ) ) );
  }
}

float MapLayer::interpolateValueAt( const hector_math::Vector2d &location,
                                    InterpolationMethod method ) const
{
  MapRealIndex index;
  // Use the layer's own resolution and dimensions for sub-cell accuracy
  if ( !math::coordinateToIndex( map()->origin2D(), rows(), cols(), location, index.row, index.col,
                                 resolution() ) )
    return UnknownValue;
  return interpolateValueAt( index, method );
}

float MapLayer::interpolateValueAt( const hector_math::Vector3d &location,
                                    InterpolationMethod method ) const
{
  return interpolateValueAt( hector_math::Vector2d( location.template topRows<2>() ), method );
}

void MapLayer::_resize( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index row_offset,
                        Eigen::Index col_offset )
{
  hector_math::GridMap<float> resized_map =
      hector_math::GridMap<float>::Constant( new_rows, new_cols, initial_value_ );
  resized_map.block( row_offset, col_offset, back_buffer_.rows(), back_buffer_.cols() ) =
      back_buffer_;
  back_buffer_ = resized_map;
}

void MapLayer::_finishUpdate( hector_math::BlockIndices block )
{
  if ( data_.rows() != back_buffer_.rows() || data_.cols() != back_buffer_.cols() ) {
    // If resize occured, copy the entire backbuffer to the data buffer
    data_ = back_buffer_;
  } else {
    // Otherwise, only copy the updated block
    data_.block( block.x0, block.y0, block.rows, block.cols ) =
        back_buffer_.block( block.x0, block.y0, block.rows, block.cols );
  }
}

size_t MapLayer::getMemoryUsage() const
{
  size_t memory_usage = sizeof( MapLayer );
  memory_usage += data_.size() * sizeof( float );
  memory_usage += back_buffer_.size() * sizeof( float );
  memory_usage += name().capacity();
  return memory_usage;
}

MapBagLayer::MapBagLayer( std::string name ) : name_( std::move( name ) ) { }
} // namespace map_bag
