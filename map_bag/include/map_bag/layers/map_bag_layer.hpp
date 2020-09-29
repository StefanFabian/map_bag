//
// Created by stefan on 18.02.26.
//

#ifndef MAP_BAG_MAP_BAG_LAYER_HPP
#define MAP_BAG_MAP_BAG_LAYER_HPP

#include "map_bag/layers/layer_base.hpp"

#include <string>

namespace map_bag
{
class Map;

/*!
 * @brief Factory base class for creating per-map layer instances.
 *
 * Each MapBagLayer creates one layer per Map in the MapBag.
 * Subclass this for both float layers (MapLayer) and typed data layers (DataLayer<T>).
 */
class MapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( MapBagLayer );

  explicit MapBagLayer( std::string name );
  virtual ~MapBagLayer() = default;

  const std::string &name() const { return name_; }

  virtual LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) = 0;

  virtual size_t getMemoryUsage() const { return sizeof( MapBagLayer ) + name_.capacity(); }

  virtual int resolutionFactor() const { return 1; }

private:
  std::string name_;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_BAG_LAYER_HPP
