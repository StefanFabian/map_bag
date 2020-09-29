//
// Created by stefan on 16.02.26.
//

#ifndef MAP_BAG_DERIVED_DATA_LAYER_HPP
#define MAP_BAG_DERIVED_DATA_LAYER_HPP

#include "map_bag/layers/data_layer.hpp"
#include "map_bag/layers/derived_layer_interface.hpp"
#include "map_bag/layers/map_bag_layer.hpp"
#include "map_bag/math/index.hpp"

#include <set>

namespace map_bag
{

template<typename T>
class DerivedDataLayer : public DataLayer<T>, public DerivedLayerInterface
{
public:
  MAP_BAG_PTR_DEFINITIONS( DerivedDataLayer<T> );

  DerivedDataLayer( std::string name, const Map *map, const T &initial_value = T{},
                    const std::set<std::string> &dependencies = { "elevation" } )
      : DataLayer<T>( map, std::move( name ), map->rows(), map->cols(), initial_value,
                      LayerType::Derived ),
        dependencies_( dependencies )
  {
  }

  DerivedDataLayer( std::string name, const Map *map, const T &initial_value,
                    const std::set<std::string> &dependencies, int resolution_factor )
      : DerivedDataLayer( std::move( name ), map, initial_value, dependencies, resolution_factor,
                          math::scaleMapSize( map->rows(), map->cols(), map->resolution(),
                                              map->resolution() * resolution_factor ) )
  {
  }

  const std::set<std::string> &dependencies() const override { return dependencies_; }

private:
  DerivedDataLayer( std::string name, const Map *map, const T &initial_value,
                    const std::set<std::string> &dependencies, int resolution_factor,
                    std::tuple<Eigen::Index, Eigen::Index> scaled_size )
      : DataLayer<T>( map, std::move( name ), std::get<0>( scaled_size ), std::get<1>( scaled_size ),
                      initial_value, resolution_factor, LayerType::Derived ),
        dependencies_( dependencies )
  {
  }

  std::set<std::string> dependencies_;

  friend class MapWriter;
};

/*!
 * @brief Factory base for derived data bag layers.
 *
 * Concrete derived data bag layers must override createLayer() to instantiate
 * the appropriate DerivedDataLayer<T> subclass.
 */
template<typename T>
class DerivedDataBagLayer : public MapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( DerivedDataBagLayer<T> );

  using MapBagLayer::MapBagLayer;
};

} // namespace map_bag

#endif // MAP_BAG_DERIVED_DATA_LAYER_HPP
