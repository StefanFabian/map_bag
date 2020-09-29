//
// Created by stefan on 18.02.26.
//

#ifndef MAP_BAG_DERIVED_LAYER_INTERFACE_HPP
#define MAP_BAG_DERIVED_LAYER_INTERFACE_HPP

#include <hector_math/types.h>

#include <set>
#include <string>

namespace map_bag
{

/*!
 * @brief Interface for derived layers (both float and data layers).
 *
 * Derived layers are computed from dependencies (other layers) and recomputed
 * when those dependencies change. This interface decouples the derived-layer
 * mechanism from the LayerBase hierarchy so that LayerBase stays clean.
 */
class DerivedLayerInterface
{
public:
  virtual ~DerivedLayerInterface() = default;

  //! The names of the layers this derived layer depends on.
  virtual const std::set<std::string> &dependencies() const = 0;

  /*!
   * @brief Recompute the derived layer for the given block.
   * @param block The block that was updated in the dependencies.
   * @return The block that was actually updated in this layer.
   */
  virtual hector_math::BlockIndices update( const hector_math::BlockIndices &block ) = 0;
};

} // namespace map_bag

#endif // MAP_BAG_DERIVED_LAYER_INTERFACE_HPP
