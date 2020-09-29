//
// Created by stefan.
//

#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_WAVEFRONT_INTEGRATOR_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_WAVEFRONT_INTEGRATOR_HPP

#include "map_bag/integrators/point_cloud.hpp"
#include "map_bag/integrators/sensor.hpp"
#include "map_bag/integrators/wavefront/candidate_manager.hpp"
#include "map_bag/integrators/wavefront/debug_logger.hpp"
#include "map_bag/integrators/wavefront/dynamic_patch_grid.hpp"
#include "map_bag/integrators/wavefront/wavefront_integrator_settings.hpp"
#include "map_bag/map_bag.hpp"
#include <set>

namespace map_bag::integrators::wavefront
{

class WavefrontIntegrator
{
public:
  MAP_BAG_PTR_DEFINITIONS( WavefrontIntegrator );

  explicit WavefrontIntegrator( float resolution, const std::string &frame,
                                WavefrontIntegratorSettings settings = {} );
  explicit WavefrontIntegrator( MapBag::SharedPtr map_bag, WavefrontIntegratorSettings settings = {} );
  virtual ~WavefrontIntegrator();

  virtual void integrate( const Sensor &sensor, const PointCloud &input_cloud );

  void reset();

  map_bag::MapBag::SharedPtr mapBag() { return map_bag_; }

  map_bag::MapBag::ConstSharedPtr mapBag() const { return map_bag_; }

  //! Attach a debug logger to receive intermediate state snapshots and section timings during
  //! integrate(). Pass nullptr to detach. When no logger is attached, the integrator only pays a
  //! null-pointer check per call site.
  void setDebugLogger( WavefrontDebugLogger::SharedPtr logger )
  {
    debug_logger_ = std::move( logger );
    candidate_manager_->setDebugLogger( debug_logger_ );
    if ( debug_logger_ )
      debug_logger_->configure( settings_ );
  }

  const WavefrontDebugLogger::SharedPtr &debugLogger() const { return debug_logger_; }

private:
  void integrateSparseCloudInMaps( const Sensor &sensor, const map_bag::clock::time_point &stamp,
                                   const std::vector<Eigen::Vector3f> &points,
                                   std::vector<Eigen::Vector3f> &remaining_points );
  bool growExistingMap( WavefrontMapData &map_data, std::vector<bool> &consumed );
  void createNewMaps( const Sensor &sensor, const map_bag::clock::time_point &stamp );
  void grow( const Sensor &sensor, const map_bag::clock::time_point &stamp );
  std::vector<MapTransition> getTransitions( const std::vector<MapPatch::SharedPtr> &patches,
                                             MapIndex source_offset );
  bool createMapFromRegion( const Sensor &sensor, const map_bag::clock::time_point &stamp,
                            const ConnectedRegion &region );
  void addPatchToMap( WavefrontMapData &data, CandidatePatch &patch, MapIndex index );
  void loadMaps( const map_bag::clock::time_point &stamp, const Eigen::AlignedBox3f &bounding_box );
  void checkAndCreateOverlap( const map_bag::clock::time_point &stamp, size_t source_map_idx,
                              const MapIndex &patch_global_index );
  void checkForOverlap( WavefrontMapData &a, WavefrontMapData &b );
  void checkForOverlaps();
  void updateMaps( const Sensor &sensor, const map_bag::clock::time_point &stamp );

  MapBag::SharedPtr map_bag_;
  WavefrontIntegratorSettings settings_;
  Eigen::Index patch_size_cells_;

  struct IntegrationData;
  std::unique_ptr<IntegrationData> integration_data_;
  std::vector<WavefrontMapData> map_data_;
  std::unique_ptr<CandidateManager> candidate_manager_;
  WavefrontDebugLogger::SharedPtr debug_logger_;
};

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_WAVEFRONT_INTEGRATOR_HPP
