//
// Created by stefan on 07.09.24.
//

#include "map_bag/layers/default/mean_filtered_layer.hpp"
#include "map_bag/map.hpp"

namespace map_bag
{

MeanFilteredMapLayer::MeanFilteredMapLayer( const Map *map, std::string name, int window_size,
                                            std::string base_layer, float initial_value )
    : DerivedMapLayer( std::move( name ), map, initial_value, { base_layer } ),
      base_layer_( std::move( base_layer ) ), window_size_( window_size / 2 )
{
  assert( ( window_size & 1 ) == 1 && "Window size must be odd." );
  // Window size is divided by two, to get the size in each direction
}

hector_math::BlockIndices MeanFilteredMapLayer::update( const hector_math::BlockIndices &block )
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
      float sum = 0;
      int count = 0;
      for ( Eigen::Index j = -window_size_; j <= window_size_; ++j ) {
        for ( Eigen::Index i = -window_size_; i <= window_size_; ++i ) {
          const float val = 0 <= row + i && row + i < rows && 0 <= col + j && col + j < cols
                                ? base_data( row + i, col + j )
                                : map_bag::UnknownValue;
          const bool is_unknown = IsUnknownValue( val );
          count += is_unknown ? 0 : 1;
          sum += is_unknown ? 0 : val;
        }
      }
      result( row, col ) = count == 0 ? UnknownValue : sum / static_cast<float>( count );
    }
  }
  return updated;
}

hector_math::BlockIndices
MeanFilteredMapLayer::updateParameters( const DerivedLayerParameters &parameters )
{
  const auto &params = dynamic_cast<const MeanFilteredLayerParameters &>( parameters );
  window_size_ = params.window_size / 2; // Divide by two, to get size in each direction
  return { 0, 0, rows(), cols() };
}

MeanFilteredMapBagLayer::MeanFilteredMapBagLayer( int window_size, std::string base_layer,
                                                  std::string name, float initial_value )
    : DerivedMapBagLayer( std::move( name ) ), base_layer_( std::move( base_layer ) ),
      window_size_( window_size ), initial_value_( initial_value )
{
  assert( ( window_size & 1 ) == 1 && "Window size must be odd." );
}

LayerBase::SharedPtr MeanFilteredMapBagLayer::createLayer( const std::shared_ptr<const Map> &map )
{
  return std::make_shared<MeanFilteredMapLayer>( map.get(), name(), window_size_, base_layer_,
                                                 initial_value_ );
}

void MeanFilteredMapBagLayer::updateParameters( const DerivedLayerParameters &parameters )
{
  const auto &params = dynamic_cast<const MeanFilteredLayerParameters &>( parameters );
  window_size_ = params.window_size;
}
} // namespace map_bag
