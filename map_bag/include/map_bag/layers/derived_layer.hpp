//
// Created by stefan on 05.08.24.
//

#ifndef MAP_BAG_DERIVED_LAYER_HPP
#define MAP_BAG_DERIVED_LAYER_HPP

#include "map_bag/layers/derived_layer_interface.hpp"
#include "map_bag/layers/map_bag_layer.hpp"
#include "map_bag/layers/map_layer.hpp"
#include <set>

namespace map_bag
{

//! Base class for all layer parameters.
struct DerivedLayerParameters {
  virtual ~DerivedLayerParameters() = default;
};

class DerivedMapLayer : public MapLayer, public DerivedLayerInterface
{
public:
  MAP_BAG_PTR_DEFINITIONS( DerivedMapLayer );

  DerivedMapLayer( std::string name, const Map *map, float initial_value = UnknownValue,
                   const std::set<std::string> &dependencies = { "elevation" } );

  DerivedMapLayer( std::string name, const Map *map, float initial_value,
                   const std::set<std::string> &dependencies, int resolution_factor );

  /*!
   * Update the derived map.
   * This method will be called once when the layer is added or created with the entire map as block.
   * @param block The block that was updated in the dependencies.
   * @return The block that was updated in this map.
   */
  hector_math::BlockIndices update( const hector_math::BlockIndices &block ) override = 0;

  const std::set<std::string> &dependencies() const override { return dependencies_; }

  size_t getMemoryUsage() const override;

private:
  /*!
   * Update the parameters of the derived layer.
   * This method will be called when the parameters of the derived layer are updated.
   * @param parameters The new parameters. Cast to the correct type before using.
   * @return The block that is updated in this layer due to the parameter changes.
   */
  virtual hector_math::BlockIndices updateParameters( const DerivedLayerParameters &parameters )
  {
    (void)parameters;
    return {};
  }

  std::set<std::string> dependencies_;

  friend class MapWriter;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/*!
 * Base class for derived map bag layers.
 */
class DerivedMapBagLayer : public MapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( DerivedMapBagLayer );

  using MapBagLayer::MapBagLayer;

private:
  /*! Update the parameters of the derived layer.
   * This method will be called when the parameters of the derived layer are updated.
   * Make sure new layers created will use the updated parameters.
   *
   * This method is exposed via the MapBagWriter.
   *
   * @param parameters The new parameters. Cast to the correct type before using.
   */
  virtual void updateParameters( const DerivedLayerParameters &parameters ) { (void)parameters; }

  friend class MapBagWriter;
};
} // namespace map_bag

#endif // MAP_BAG_DERIVED_LAYER_HPP
