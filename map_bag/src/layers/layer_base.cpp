//
// Created by stefan on 16.02.26.
//

#include "map_bag/layers/layer_base.hpp"
#include "map_bag/map.hpp"

namespace map_bag
{

LayerBase::LayerBase( const Map *map, std::string name, LayerType type )
    : LayerBase( map, std::move( name ), 1, type )
{
}

LayerBase::LayerBase( const Map *map, std::string name, int resolution_factor, LayerType type )
    : name_( std::move( name ) ), map_( map ), resolution_( map_->resolution() * resolution_factor ),
      resolution_factor_( resolution_factor ), type_( type )
{
  if ( resolution_factor < 1 || ( resolution_factor & ( resolution_factor - 1 ) ) != 0 ) {
    throw std::invalid_argument( "Resolution factor must be 1 or a power of 2." );
  }
}

void LayerBase::_notifyUpdate( hector_math::BlockIndices block )
{
  notifyUpdateListeners( MapLayerUpdateProvider::UpdateInformation{
      .layer = std::dynamic_pointer_cast<LayerBase>( shared_from_this() ), .updated_block = block } );
}

} // namespace map_bag
