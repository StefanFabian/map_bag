//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_DEBUG_LOGGER_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_DEBUG_LOGGER_HPP

#include "map_bag/_internal/defs.hpp"
#include "map_bag/integrators/point_cloud.hpp"
#include "map_bag/integrators/sensor.hpp"
#include "map_bag/integrators/wavefront/candidate_manager.hpp"
#include "map_bag/integrators/wavefront/connected_region.hpp"
#include "map_bag/integrators/wavefront/dynamic_patch_grid.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"
#include "map_bag/map_transition.hpp"
#include <memory>
#include <vector>

namespace map_bag::integrators::wavefront
{

//! State of a newly created map, see WavefrontDebugLogger::logMapCreated. All members reference
//! integrator-owned state that is only valid for the duration of the call.
struct MapCreationInfo {
  //! The new map with its fully populated patch grid, as registered with the integrator.
  const WavefrontMapData &map_data;
  //! Connected candidate region the map was created from. Its patches are removed from the
  //! candidate manager right after the map was created.
  const ConnectedRegion &region;
  //! Patches adopted from neighbouring maps because they were connected to the region.
  const std::vector<MapPatch::SharedPtr> &connected_map_patches;
  //! Transitions to the neighbouring maps, written to the new map in the bag.
  const std::vector<MapTransition> &transitions;
  map_bag::clock::time_point stamp;
};

//! Hook interface for inspecting WavefrontIntegrator state during integration. The base class
//! implements all hooks as no-ops so the integrator can call them unconditionally with negligible
//! overhead when no concrete logger is attached. Concrete implementations live outside the
//! map_bag library (e.g. in map_bag_ros) so this header has no ROS dependency.
class WavefrontDebugLogger
{
public:
  using SharedPtr = std::shared_ptr<WavefrontDebugLogger>;
  using ConstSharedPtr = std::shared_ptr<const WavefrontDebugLogger>;

  virtual ~WavefrontDebugLogger() = default;

  //! Called once when the logger is attached to an integrator, before any integrate() call.
  //! Carries integrator settings that stay constant across integrations.
  virtual void configure( const WavefrontIntegratorSettings & /*settings*/ ) { }

  virtual void beginIntegration( const Sensor & /*sensor*/,
                                 const map_bag::clock::time_point & /*stamp*/ )
  {
  }

  virtual void logInputCloud( const PointCloud & /*cloud*/ ) { }

  virtual void logFilteredSurfacePoints( const std::vector<Eigen::Vector3f> & /*points*/,
                                         const std::string & /*frame*/ )
  {
  }

  virtual void logCandidates( const CandidateManager & /*candidates*/, double /*resolution*/,
                              const std::string & /*frame*/ )
  {
  }

  virtual void logEvictedCandidate( const CandidatePatch & /*patch*/ ) { }

  virtual void logMapData( const std::vector<WavefrontMapData> & /*map_data*/,
                           const std::string & /*frame*/ )
  {
  }

  //! Called after a new map was created from a connected candidate region, registered with the
  //! integrator and added to the bag.
  virtual void logMapCreated( const MapCreationInfo & /*info*/ ) { }

  //! Called just before two maps are merged: `merged` (absorbed, removed from the bag) into
  //! `target`. Both grids are still intact at this point.
  virtual void logMapMerge( const WavefrontMapData & /*target*/, const WavefrontMapData & /*merged*/,
                            const map_bag::clock::time_point & /*stamp*/ )
  {
  }

  virtual void beginSection( const char * /*name*/ ) { }

  virtual void endSection( const char * /*name*/ ) { }
};

//! RAII helper: marks the lifetime of a code block as a named section on the logger.
struct ScopedDebugSection {
  WavefrontDebugLogger *logger;
  const char *name;

  ScopedDebugSection( const WavefrontDebugLogger::SharedPtr &l, const char *n )
      : logger( l.get() ), name( n )
  {
    if ( logger )
      logger->beginSection( name );
  }

  ~ScopedDebugSection()
  {
    if ( logger )
      logger->endSection( name );
  }

  ScopedDebugSection( const ScopedDebugSection & ) = delete;
  ScopedDebugSection &operator=( const ScopedDebugSection & ) = delete;
};

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_DEBUG_LOGGER_HPP
