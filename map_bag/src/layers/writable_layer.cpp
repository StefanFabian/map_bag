//
// Created by stefan on 02.08.24.
//

#include "map_bag/layers/writable_layer.hpp"
#include "map_bag/_internal/map_layer_writer.hpp"
#include "map_bag/map.hpp"
#include "map_bag/math/index.hpp"

namespace map_bag
{

WritableMapLayer::WritableMapLayer( const Map *map, std::string name,
                                    const hector_math::GridMap<float> &data, float initial_value )
    : MapLayer( map, std::move( name ), data, initial_value )
{
}

WritableMapLayer::WritableMapLayer( const Map *map, std::string name,
                                    const hector_math::GridMap<float> &data, float initial_value,
                                    int resolution_factor )
    : MapLayer( map, std::move( name ), data, initial_value, resolution_factor )
{
}

WritableMapBagLayer::WritableMapBagLayer( std::string name, float initial_value,
                                          int resolution_factor )
    : MapBagLayer( std::move( name ) ), initial_value_( initial_value ),
      resolution_factor_( resolution_factor )
{
}

LayerBase::SharedPtr WritableMapBagLayer::createLayer( const std::shared_ptr<const Map> &map )
{
  auto [rows, cols] = math::scaleMapSize( map->rows(), map->cols(), map->resolution(),
                                          map->resolution() * resolution_factor_ );
  if ( resolution_factor_ == 1 ) {
    return std::make_shared<WritableMapLayer>(
        map.get(), name(), hector_math::GridMapf::Constant( rows, cols, initial_value_ ),
        initial_value_ );
  }
  return std::make_shared<WritableMapLayer>(
      map.get(), name(), hector_math::GridMapf::Constant( rows, cols, initial_value_ ),
      initial_value_, resolution_factor_ );
}
} // namespace map_bag
