//
// Created by stefan on 16.02.26.
//

#ifndef MAP_BAG_WRITABLE_DATA_LAYER_HPP
#define MAP_BAG_WRITABLE_DATA_LAYER_HPP

#include "map_bag/layers/data_layer.hpp"
#include "map_bag/layers/map_bag_layer.hpp"
#include "map_bag/math/index.hpp"

namespace map_bag
{

template<typename T>
class DataLayerWriter;

template<typename T>
class WritableDataLayer final : public DataLayer<T>
{
public:
  MAP_BAG_PTR_DEFINITIONS( WritableDataLayer<T> );

  WritableDataLayer( const Map *map, std::string name, const T &initial_value = T{} )
      : DataLayer<T>( map, std::move( name ), map->rows(), map->cols(), initial_value,
                      LayerType::Writable )
  {
  }

  WritableDataLayer( const Map *map, std::string name, const T &initial_value, int resolution_factor )
      : WritableDataLayer( map, std::move( name ), initial_value, resolution_factor,
                           math::scaleMapSize( map->rows(), map->cols(), map->resolution(),
                                               map->resolution() * resolution_factor ) )
  {
  }

private:
  WritableDataLayer( const Map *map, std::string name, const T &initial_value,
                     int resolution_factor, std::tuple<Eigen::Index, Eigen::Index> scaled_size )
      : DataLayer<T>( map, std::move( name ), std::get<0>( scaled_size ), std::get<1>( scaled_size ),
                      initial_value, resolution_factor, LayerType::Writable )
  {
  }

  friend class DataLayerWriter<T>;
  friend class MapWriter;
  friend class Map;
};

template<typename T>
class WritableDataBagLayer : public MapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( WritableDataBagLayer<T> );

  explicit WritableDataBagLayer( std::string name, const T &initial_value = T{},
                                 int resolution_factor = 1 )
      : MapBagLayer( std::move( name ) ), initial_value_( initial_value ),
        resolution_factor_( resolution_factor )
  {
  }

  LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) override
  {
    if ( resolution_factor_ == 1 ) {
      return std::make_shared<WritableDataLayer<T>>( map.get(), this->name(), initial_value_ );
    }
    return std::make_shared<WritableDataLayer<T>>( map.get(), this->name(), initial_value_,
                                                   resolution_factor_ );
  }

  int resolutionFactor() const override { return resolution_factor_; }

private:
  T initial_value_;
  int resolution_factor_;
};

} // namespace map_bag

#endif // MAP_BAG_WRITABLE_DATA_LAYER_HPP
