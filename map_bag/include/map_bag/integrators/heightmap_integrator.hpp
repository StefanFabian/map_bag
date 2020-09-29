//
// Created by Stefan Fabian on 28.12.20.
//

#ifndef MAP_BAG_INTEGRATORS_HEIGHTMAP_INTEGRATOR_H
#define MAP_BAG_INTEGRATORS_HEIGHTMAP_INTEGRATOR_H

#include "map_bag/integrators/integrator_settings.hpp"
#include "map_bag/map_bag.hpp"

namespace map_bag
{
namespace integrators
{

struct HeightmapIntegratorSettings : public IntegratorSettings {
};

class HeightmapIntegrator
{
public:
  MAP_BAG_PTR_DEFINITIONS( HeightmapIntegrator );

  enum IntegratorMode {
    //! Writes known values (non-nan) from source to target
    SourceKnown,
    //! Writes values from source to unknown (nan) target fields
    TargetUnknown,
    //! Writes everything from source to target
    All,
    //! Sets all values of target greater than those in source to the value in source. NaNs are ignored.
    UpperBound,
    //! Sets all values of target smaller than those in source to the value in source. NaNs are ignored
    LowerBound
  };

  explicit HeightmapIntegrator( MapBag::SharedPtr map, HeightmapIntegratorSettings settings = {} )
      : map_( std::move( map ) ), settings_( std::move( settings ) )
  {
  }

  ~HeightmapIntegrator() = default;

  /*!
   * Integrates the given height map into the world height elevation this integrator is operating on.
   * @param heightmap The input height elevation.
   * @param mode Mode that sets which fields will be written.
   */
  virtual void integrate( const HeightmapRef::ConstSharedPtr &heightmap,
                          IntegratorMode mode = SourceKnown );

  MapBag::ConstSharedPtr map() const { return map_; }

  MapBag::SharedPtr map() { return map_; }

protected:
  MapBag::SharedPtr map_;
  HeightmapIntegratorSettings settings_;
};
} // namespace integrators
} // namespace map_bag

#endif // MAP_BAG_INTEGRATORS_HEIGHTMAP_INTEGRATOR_H
