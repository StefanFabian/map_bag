//
// Created by stefan on 02.08.24.
//

#ifndef MAP_BAG_WRITABLE_LAYER_HPP
#define MAP_BAG_WRITABLE_LAYER_HPP

#include "map_bag/layers/map_bag_layer.hpp"
#include "map_bag/layers/map_layer.hpp"

#include <mutex>

namespace map_bag
{

class MapLayerWriter;

class WritableMapLayer final : public MapLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( WritableMapLayer );

  WritableMapLayer( const Map *map, std::string name, const hector_math::GridMap<float> &data,
                    float initial_value = UnknownValue );

  WritableMapLayer( const Map *map, std::string name, const hector_math::GridMap<float> &data,
                    float initial_value, int resolution_factor );

private:
  friend class MapLayerWriter;
  friend class MapWriter;
  friend class Map;
};

class WritableMapBagLayer : public MapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( WritableMapBagLayer );

  explicit WritableMapBagLayer( std::string name, float initial_value = UnknownValue,
                                int resolution_factor = 1 );

  LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) override;

  int resolutionFactor() const override { return resolution_factor_; }

private:
  float initial_value_;
  int resolution_factor_;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace map_bag

#include "map_bag/_internal/map_layer_writer.hpp"

#endif // WRITABLE_MAP_LAYER_HPP
