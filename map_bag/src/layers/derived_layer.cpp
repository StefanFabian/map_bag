//
// Created by stefan on 02.08.24.
//

#include "map_bag/layers/derived_layer.hpp"
#include "map_bag/map.hpp"
#include "map_bag/math/index.hpp"

namespace map_bag
{

DerivedMapLayer::DerivedMapLayer( std::string name, const Map *map, float initial_value,
                                  const std::set<std::string> &dependencies )
    : MapLayer( map, std::move( name ),
                hector_math::GridMapf::Constant( map->rows(), map->cols(), initial_value ),
                initial_value, LayerType::Derived ),
      dependencies_( dependencies )
{
}

DerivedMapLayer::DerivedMapLayer( std::string name, const Map *map, float initial_value,
                                  const std::set<std::string> &dependencies, int resolution_factor )
    : MapLayer(
          map, std::move( name ),
          [&]() {
            auto [rows, cols] = math::scaleMapSize( map->rows(), map->cols(), map->resolution(),
                                                    map->resolution() * resolution_factor );
            return hector_math::GridMapf::Constant( rows, cols, initial_value );
          }(),
          initial_value, resolution_factor, LayerType::Derived ),
      dependencies_( dependencies )
{
}

size_t DerivedMapLayer::getMemoryUsage() const
{
  size_t memory_usage = MapLayer::getMemoryUsage();
  memory_usage += sizeof( DerivedMapLayer ) - sizeof( MapLayer );
  for ( const auto &dep : dependencies_ ) { memory_usage += sizeof( dep ) + dep.capacity(); }
  return memory_usage;
}

} // namespace map_bag
