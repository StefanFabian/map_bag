//
// Created by stefan on 27.08.24.
//

#include "map_bag/layers/default/step_layer.hpp"
#include "map_bag/map.hpp"

namespace map_bag
{

StepMapLayer::StepMapLayer( const Map *map, std::string name, int window_size, std::string base_layer,
                            float initial_value, bool use_absolute_difference )
    : DerivedMapLayer( std::move( name ), map, initial_value, { base_layer } ),
      base_layer_( std::move( base_layer ) ), window_size_( window_size / 2 ),
      use_absolute_difference_( use_absolute_difference )
{
  assert( ( window_size & 1 ) == 1 && "Window size must be odd." );
  // Window size is divided by two, to get the size in each direction
}

hector_math::BlockIndices StepMapLayer::update( const hector_math::BlockIndices &block )
{
  const MapLayer::SharedPtr &layer = map()->getLayer( base_layer_ );
  const auto &base_data = layer->data();
  hector_math::BlockIndices updated = block;
  auto &result = backbuffer();

  const Eigen::Index rows = result.rows();
  const Eigen::Index cols = result.cols();
  const auto xend = std::min<Eigen::Index>( block.x0 + block.rows + window_size_, rows - 1 );
  const auto yend = std::min<Eigen::Index>( block.y0 + block.cols + window_size_, cols - 1 );
  const auto x0 = std::max<Eigen::Index>( block.x0 - window_size_, 0 );
  const auto y0 = std::max<Eigen::Index>( block.y0 - window_size_, 0 );
  updated.includeInPlace( x0, y0 );
  updated.includeInPlace( xend, yend );

  for ( Eigen::Index col = y0; col <= yend; ++col ) {
    for ( Eigen::Index row = x0; row <= xend; ++row ) {
      const float center = base_data( row, col );
      if ( IsUnknownValue( center ) ) {
        result( row, col ) = UnknownValue;
        continue;
      }
      float max_diff = map_bag::UnknownValue;
      for ( Eigen::Index j = -window_size_; j <= window_size_; ++j ) {
        for ( Eigen::Index i = -window_size_; i <= window_size_; ++i ) {
          if ( i == 0 && j == 0 )
            continue;

          const bool in_bounds = 0 <= row + i && row + i < rows && 0 <= col + j && col + j < cols;
          const float val = in_bounds ? base_data( row + i, col + j ) : map_bag::UnknownValue;

          if ( IsUnknownValue( val ) )
            continue;

          const float diff = use_absolute_difference_ ? std::abs( val - center ) : val - center;

          if ( IsUnknownValue( max_diff ) || std::abs( diff ) > std::abs( max_diff ) )
            max_diff = diff;
        }
      }
      result( row, col ) = max_diff;
    }
  }
  return updated;
}

hector_math::BlockIndices StepMapLayer::updateParameters( const DerivedLayerParameters &parameters )
{
  const auto &params = dynamic_cast<const StepLayerParameters &>( parameters );
  // Window size is divided by two, to get the size in each direction
  window_size_ = params.window_size / 2;
  return { 0, 0, rows(), cols() };
}

StepMapBagLayer::StepMapBagLayer( int window_size, std::string base_layer, std::string name,
                                  float initial_value, bool use_absolute_difference )
    : DerivedMapBagLayer( std::move( name ) ), base_layer_( std::move( base_layer ) ),
      window_size_( window_size ), initial_value_( initial_value ),
      use_absolute_difference_( use_absolute_difference )
{
  assert( ( window_size & 1 ) == 1 && "Window size must be odd." );
}

LayerBase::SharedPtr StepMapBagLayer::createLayer( const std::shared_ptr<const Map> &map )
{
  return std::make_shared<StepMapLayer>( map.get(), name(), window_size_, base_layer_,
                                         initial_value_, use_absolute_difference_ );
}

void StepMapBagLayer::updateParameters( const DerivedLayerParameters &parameters )
{
  const auto &params = dynamic_cast<const StepLayerParameters &>( parameters );
  window_size_ = params.window_size;
}
} // namespace map_bag
