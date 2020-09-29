//
// Created by stefan.
//

#include "map_bag/integrators/wavefront/wavefront_integrator.hpp"
#include "map_bag/integrators/wavefront/connected_region.hpp"
#include "map_bag/integrators/wavefront/integration/sparse_lidar_integration.hpp"
#include "map_bag/integrators/wavefront/map_operations.hpp"
#include "map_bag/integrators/wavefront/map_patch.hpp"
#include "map_bag/integrators/wavefront/patch_operations.hpp"
#include <cassert>
#include <hector_math/iterators/eigen_iterator.h>
#include <hector_math/map_operations/fit_plane.h>
#include <map_bag/edit/map_bag_writer.hpp>

namespace map_bag::integrators::wavefront
{

namespace
{

Eigen::AlignedBox3f filterPoints( const Sensor &sensor, const PointCloud &input_cloud,
                                  std::vector<Eigen::Vector3f> &filtered_points )
{
  const Eigen::Vector3f sensor_pos = sensor.pose.translation().cast<float>();
  const double min_dist_squared = sensor.min_distance_to_sensor * sensor.min_distance_to_sensor;
  const double max_dist_squared = sensor.max_distance_to_sensor * sensor.max_distance_to_sensor;

  Eigen::AlignedBox3f bbox;
  filtered_points.clear();
  for ( Eigen::Index i = 0; i < input_cloud.xyz.cols(); ++i ) {
    if ( input_cloud.valid.size() > i && !input_cloud.valid( i ) )
      continue;
    const Eigen::Vector3f pt = input_cloud.xyz.col( i );
    if ( !pt.allFinite() || pt.isZero() )
      continue;
    const float dist_sq = ( pt - sensor_pos ).squaredNorm();
    if ( dist_sq < min_dist_squared || dist_sq > max_dist_squared )
      continue;
    bbox.extend( pt );
    filtered_points.push_back( pt );
  }
  return bbox;
}

ConnectionType getConnection( const WavefrontPatch &patch, const WavefrontMapData &data,
                              const MapIndex &local_index,
                              const WavefrontIntegratorSettings &settings )
{
  ConnectionType result = ConnectionType::None;
  for ( int dr = -1; dr <= 1; ++dr ) {
    for ( int dc = -1; dc <= 1; ++dc ) {
      if ( std::abs( dr ) + std::abs( dc ) != 1 )
        continue;
      const Eigen::Index nr = local_index.row + dr;
      const Eigen::Index nc = local_index.col + dc;
      if ( nr < 0 || nc < 0 || nr >= data.patches.rows() || nc >= data.patches.cols() )
        continue;
      const auto &neighbour = data.patches( nr, nc );
      if ( !neighbour || !neighbour->isConnectedTo( patch, settings ) )
        continue;
      const double map_z = data.map->getPlaneZAt( neighbour->origin.head<2>() );
      if ( neighbour->isStronglyInMap( map_z, settings.split_threshold ) )
        return ConnectionType::Strong;
      result = ConnectionType::Weak;
    }
  }
  return result;
}

} // namespace

struct WavefrontIntegrator::IntegrationData {
  std::vector<Eigen::Vector3f> filtered_points;
  std::vector<Eigen::Vector3f> remaining_points;
  map_bag::clock::time_point stamp;
};

WavefrontIntegrator::WavefrontIntegrator( float resolution, const std::string &frame,
                                          WavefrontIntegratorSettings settings )
    : WavefrontIntegrator( std::make_shared<MapBag>( resolution, frame ), std::move( settings ) )
{
}

WavefrontIntegrator::WavefrontIntegrator( MapBag::SharedPtr map_bag,
                                          WavefrontIntegratorSettings settings )
    : map_bag_( std::move( map_bag ) ), settings_( std::move( settings ) )
{
  if ( !map_bag_->hasLayer( "variance" ) ) {
    map_bag_->addLayer( std::make_shared<WritableMapBagLayer>( "variance" ) );
  }
  patch_size_cells_ = settings_.cellsPerPatch( map_bag_->resolution() );
  settings_.patch_size_m = patch_size_cells_ * map_bag_->resolution();

  integration_data_ = std::make_unique<IntegrationData>();
  candidate_manager_ =
      std::make_unique<CandidateManager>( settings_, map_bag_->resolution(), patch_size_cells_ );
}

WavefrontIntegrator::~WavefrontIntegrator() = default;

void WavefrontIntegrator::reset()
{
  auto writer = map_bag_->lockForWrite();
  writer->clear();
  map_data_.clear();
  candidate_manager_->clearCandidates();
}

void WavefrontIntegrator::integrate( const Sensor &sensor, const PointCloud &input_cloud )
{
  assert( sensor.frame_id == map_bag_->frame() && "Sensor frame_id must match the map bag frame" );
  assert( input_cloud.header.frame == map_bag_->frame() &&
          "Point cloud frame must match the map bag frame" );
  ScopedDebugSection section_integrate( debug_logger_, "integrate" );
  integration_data_->stamp = input_cloud.header.stamp;
  const auto &stamp = integration_data_->stamp;
  if ( debug_logger_ ) {
    debug_logger_->beginIntegration( sensor, integration_data_->stamp );
    debug_logger_->logInputCloud( input_cloud );
  }

  auto &filtered_points = integration_data_->filtered_points;
  filtered_points.clear();
  Eigen::AlignedBox3f bbox;
  {
    ScopedDebugSection section( debug_logger_, "filter" );
    bbox = filterPoints( sensor, input_cloud, filtered_points );
  }
  if ( debug_logger_ )
    debug_logger_->logFilteredSurfacePoints( filtered_points, input_cloud.header.frame );

  {
    ScopedDebugSection section( debug_logger_, "loadMaps" );
    loadMaps( stamp, bbox );
  }

  auto &remaining_points = integration_data_->remaining_points;
  remaining_points.clear();
  {
    ScopedDebugSection section( debug_logger_, "integrateInMaps" );
    integrateSparseCloudInMaps( sensor, stamp, filtered_points, remaining_points );
  }

  {
    ScopedDebugSection section( debug_logger_, "updateCandidates" );
    candidate_manager_->integrateSparseLidarCloud( sensor, integration_data_->stamp,
                                                   remaining_points );
  }
  {
    ScopedDebugSection section( debug_logger_, "grow" );
    grow( sensor, stamp );
  }
  {
    ScopedDebugSection section( debug_logger_, "updateMaps" );
    updateMaps( sensor, stamp );
  }

  if ( debug_logger_ ) {
    debug_logger_->logCandidates( *candidate_manager_, map_bag_->resolution(), map_bag_->frame() );
    debug_logger_->logMapData( map_data_, map_bag_->frame() );
  }
}

void WavefrontIntegrator::integrateSparseCloudInMaps( const Sensor &sensor,
                                                      const map_bag::clock::time_point &stamp,
                                                      const std::vector<Eigen::Vector3f> &points,
                                                      std::vector<Eigen::Vector3f> &remaining_points )
{
  using namespace sparse_lidar_integration;
  const double resolution = map_bag_->resolution();

  remaining_points.reserve( points.size() );
  for ( size_t i = 0; i < points.size(); ++i ) {
    const auto &point = points[i];
    const MapIndex index =
        computePatchIndex( point.head<2>().cast<double>(), patch_size_cells_, resolution );

    bool integrated = false;
    for ( auto &map_data : map_data_ ) {
      auto patch = map_data.getPatch( index );
      if ( !patch )
        continue;
      Eigen::Index row, col;
      if ( !map_bag::math::coordinateToIndex( patch->origin.head<2>(), patch->cells.rows(),
                                              patch->cells.cols(), point.head<2>().cast<double>(),
                                              row, col, resolution ) )
        continue;
      if ( !pointBelongsInPatch( *patch, row, col, point, settings_, resolution ) ||
           !collectInMapPatch( *patch, point, sensor, resolution ) )
        continue;
      map_data.updated = true;
      map_data.last_update_time = stamp;
      integrated = true;
      break;
    }
    if ( !integrated )
      remaining_points.push_back( point );
  }

  for ( auto &map_data : map_data_ ) {
    if ( !map_data.updated )
      continue;
    for ( Eigen::Index col = 0; col < map_data.patches.cols(); ++col ) {
      for ( Eigen::Index row = 0; row < map_data.patches.rows(); ++row ) {
        auto &patch = map_data.patches( row, col );
        if ( !patch || !patch->updated_in_current_scan )
          continue;
        integrateScanInMapPatch( *patch, sensor, resolution, settings_ );
        // updatePatchStatistics consumes the dirty signal (resets update_count). updateMaps decides
        // which patches to flush from update_count/needs_layer_write, so preserve the layer-write
        // intent here or the freshly integrated cells never reach the published layer.
        patch->needs_layer_write = true;
        updatePatchStatistics( stamp, *patch, settings_, resolution );
        updatePatchPlane( *patch, resolution );
      }
    }
  }
}

bool WavefrontIntegrator::growExistingMap( WavefrontMapData &map_data, std::vector<bool> &consumed )
{
  const int fully_merged_threshold =
      settings_.patch_merge_discard_if_below_known_ratio * patch_size_cells_ * patch_size_cells_;
  bool grown = false;
  ssize_t i = -1;
  for ( auto &candidate : *candidate_manager_ ) {
    ++i;
    if ( consumed[i] )
      continue; // Was already consumed by this map in a previous iteration
    if ( candidate.ceilingProbability() > 0.5f )
      continue;
    MapIndex local_index( candidate.index.row - map_data.offset.row,
                          candidate.index.col - map_data.offset.col );
    if ( local_index.row < -1 || local_index.col < -1 ||
         local_index.row > map_data.patches.rows() || local_index.col > map_data.patches.cols() ) {
      continue;
    }
    float plane_limit =
        map_data.map->getPlaneZAt( candidate.origin.head<2>() ) + settings_.patch_max_height;
    if ( candidate.min > plane_limit ) {
      continue;
    }
    if ( 0 <= local_index.row && local_index.row < map_data.patches.rows() &&
         0 <= local_index.col && local_index.col < map_data.patches.cols() ) {
      // If inside existing bounds, check if there is a patch there -> merge, otherwise proceed with same connection check
      auto &map_patch = map_data.patches( local_index.row, local_index.col );
      if ( map_patch != nullptr ) {
        double upper_limit = std::min<double>( map_patch->max, plane_limit );
        if ( upper_limit > candidate.min && candidate.max > map_patch->min ) {
          if ( mergePatch( *map_patch, candidate, map_bag_->resolution(), settings_ ) ) {
            map_data.updated = true;
            map_patch->needs_layer_write = true;
            candidate.consumed = true;
            consumed[i] = true;
          }
        }
        continue;
      }
    }

    const ConnectionType connection = getConnection( candidate, map_data, local_index, settings_ );
    if ( connection == ConnectionType::None )
      continue;
    if ( connection == ConnectionType::Weak ) {
      candidate.expansion_candidate = true;
      continue;
    }
    addPatchToMap( map_data, candidate, local_index );
    candidate.consumed = true;
    consumed[i] = true;
    grown = true;
  }

  return grown;
}

void WavefrontIntegrator::createNewMaps( const Sensor &sensor,
                                         const map_bag::clock::time_point &stamp )
{
  const MapIndex sensor_index = computePatchIndex( sensor.pose.translation().head<2>().cast<double>(),
                                                   patch_size_cells_, map_bag_->resolution() );
  const auto regions =
      findConnectedRegions( *candidate_manager_, settings_.map_creation_min_ground_patches );
  for ( const auto &region : regions ) {
    const int ready_count = static_cast<int>( std::count_if(
        region.patches.begin(), region.patches.end(),
        []( const auto &region_patch ) { return region_patch.patch->canCreateNewMap(); } ) );
    if ( ready_count < settings_.map_creation_min_ground_patches )
      continue;

    const bool should_create =
        std::any_of( region.patches.begin(), region.patches.end(), [&]( const auto &region_patch ) {
          const auto &patch = *region_patch.patch;
          bool close_to_sensor = sensor_index.manhattanDistance( patch.index ) <=
                                 settings_.map_creation_sensor_adjacency_patches;
          return patch.expansion_candidate ||
                 ( close_to_sensor && patch.planeDistanceTo( sensor.pose.translation() ) > 0 );
        } );
    if ( !should_create )
      continue;

    if ( !createMapFromRegion( sensor, stamp, region ) )
      continue;
    for ( const auto &region_patch : region.patches ) region_patch.patch->consumed = true;
  }
  candidate_manager_->removeConsumed();
}

void WavefrontIntegrator::checkForOverlaps()
{
  for ( size_t i = 0; i < map_data_.size(); ++i ) {
    for ( size_t j = i + 1; j < map_data_.size(); ++j ) {
      // checkForOverlap( map_data_[i], map_data_[j] );
    }
  }
}

void WavefrontIntegrator::grow( const Sensor &sensor, const map_bag::clock::time_point &stamp )
{
  // expansion_candidate is per-cycle state -> Clear old flags.
  for ( auto &candidate : *candidate_manager_ ) candidate.expansion_candidate = false;

  // First grow existing maps
  std::vector<bool> consumed( candidate_manager_->size() );
  for ( auto &map : map_data_ ) {
    // Used to separately track which patches a map has already consumed, so they don't consume
    // them multiple times
    consumed.assign( candidate_manager_->size(), false );
    int i = 0;
    while ( growExistingMap( map, consumed ) && i < 20 ) ++i;
  }
  candidate_manager_->removeConsumed();

  // Create new maps
  createNewMaps( sensor, stamp );
}

namespace
{
//! Collects the patches of the given map that adjoin the region patch on a side the region's
//! traversal actually reaches, so the new map only transitions to maps that can be walked into
//! from within the region.
void addNeighbours( const ConnectedRegion &region, const RegionPatch &region_patch,
                    const WavefrontMapData &map_data, const WavefrontIntegratorSettings &settings,
                    std::vector<MapPatch::SharedPtr> &neighbours, hector_math::BlockIndices &block )
{
  const CandidatePatch &patch = *region_patch.patch;
  for ( int side = 0; side < 4; ++side ) {
    if ( !region_patch.reaches( side ) )
      continue;
    const MapIndex neighbour_index = neighbourIndex( patch.index, side );
    auto neighbour_patch = map_data.getPatch( neighbour_index );
    if ( !neighbour_patch )
      continue;
    if ( !patch.isConnectedTo( *neighbour_patch, settings ) )
      continue;

    if ( bool already_added =
             std::any_of( neighbours.begin(), neighbours.end(),
                          [&]( const auto &p ) { return p->index == neighbour_index; } );
         already_added )
      continue;
    if ( bool has_region_patch =
             std::any_of( region.patches.begin(), region.patches.end(),
                          [&]( const auto &p ) { return p.patch->index == neighbour_index; } );
         has_region_patch )
      continue;
    neighbours.push_back( neighbour_patch );
    block.includeInPlace( neighbour_index.row, neighbour_index.col );
  }
}

} // namespace

std::vector<MapTransition>
WavefrontIntegrator::getTransitions( const std::vector<MapPatch::SharedPtr> &patches, MapIndex offset )
{
  std::vector<MapTransition> transitions;
  auto getMapData = [&]( const MapPatch::SharedPtr &patch ) -> const WavefrontMapData & {
    for ( auto &map_data : map_data_ ) {
      if ( map_data.map == patch->map )
        return map_data;
    }
    throw std::runtime_error( "Map not found in map_data_" );
  };
  // Transition blocks are in map cell coordinates, so a patch contributes the block of cells it
  // covers, not its patch index.
  auto cellBlock = [this]( Eigen::Index patch_row, Eigen::Index patch_col ) {
    return hector_math::BlockIndices( patch_row * patch_size_cells_, patch_col * patch_size_cells_,
                                      patch_size_cells_, patch_size_cells_ );
  };
  auto mergeTransitions = [&]() {
    bool merged = true;
    while ( merged ) {
      merged = false;
      for ( size_t i = 0; i < transitions.size(); ++i ) {
        for ( size_t j = i + 1; j < transitions.size(); ++j ) {
          if ( transitions[i].target_map_id != transitions[j].target_map_id )
            continue;
          if ( transitions[i].source_block.manhattanDistance( transitions[j].source_block ) > 1 )
            continue;
          transitions[i].source_block.includeInPlace( transitions[j].source_block );
          transitions[i].target_block.includeInPlace( transitions[j].target_block );
          transitions.erase( transitions.begin() + j );
          --j;
          merged = true;
        }
      }
    }
  };
  for ( const auto &patch : patches ) {
    const auto &map_data = getMapData( patch );
    const auto source_block =
        cellBlock( patch->index.row - offset.row, patch->index.col - offset.col );
    const auto target_block =
        cellBlock( patch->index.row - map_data.offset.row, patch->index.col - map_data.offset.col );
    bool processed = false;
    for ( auto &transition : transitions ) {
      if ( transition.target_map_id != patch->map->id() )
        continue;
      const Eigen::Index dist = transition.target_block.manhattanDistance( target_block );
      if ( dist > 1 ) {
        continue;
      }
      if ( dist < 1 ) {
        processed = true; // Already in the block
        break;
      }
      transition.target_block.includeInPlace( target_block );
      // This resized the block, so we may need to merge transitions.
      transition.source_block.includeInPlace( source_block );
      processed = true;
      break;
    }
    if ( processed )
      continue;
    transitions.push_back( MapTransition{ patch->map->id(), source_block, target_block } );
  }
  mergeTransitions();
  return transitions;
}

bool WavefrontIntegrator::createMapFromRegion( const Sensor &sensor,
                                               const map_bag::clock::time_point &stamp,
                                               const ConnectedRegion &region )
{
  hector_math::BlockIndices block;
  std::vector<MapPatch::SharedPtr> connected_map_patches;
  for ( const auto &region_patch : region.patches ) {
    block.includeInPlace( region_patch.patch->index.row, region_patch.patch->index.col );
    for ( auto &map_data : map_data_ ) {
      addNeighbours( region, region_patch, map_data, settings_, connected_map_patches, block );
    }
  }

  const auto rows = block.rows * patch_size_cells_;
  const auto cols = block.cols * patch_size_cells_;
  const auto min =
      computePatchOrigin( block.x0, block.y0, patch_size_cells_, map_bag_->resolution() );
  const auto max = computePatchOrigin( block.x0 + block.rows - 1, block.y0 + block.cols - 1,
                                       patch_size_cells_, map_bag_->resolution() );
  const auto center = ( min + max ) / 2.0;

  hector_math::GridMapf data( rows, cols );
  data.setConstant( map_bag::UnknownValue );
  hector_math::GridMapf variance( rows, cols );
  variance.setConstant( map_bag::UnknownValue );
  for ( const auto &region_patch : region.patches ) {
    const auto &patch = *region_patch.patch;
    const Eigen::Index lr = ( patch.index.row - block.x0 ) * patch_size_cells_;
    const Eigen::Index lc = ( patch.index.col - block.y0 ) * patch_size_cells_;
    data.block( lr, lc, patch_size_cells_, patch_size_cells_ ) = elevationView( patch.cells );
    variance.block( lr, lc, patch_size_cells_, patch_size_cells_ ) = varianceView( patch.cells );
  }
  for ( const auto &map_patch : connected_map_patches ) {
    const Eigen::Index lr = ( map_patch->index.row - block.x0 ) * patch_size_cells_;
    const Eigen::Index lc = ( map_patch->index.col - block.y0 ) * patch_size_cells_;
    data.block( lr, lc, patch_size_cells_, patch_size_cells_ ) = elevationView( map_patch->cells );
    variance.block( lr, lc, patch_size_cells_, patch_size_cells_ ) = varianceView( map_patch->cells );
  }

  const auto plane = hector_math::fitPlaneXY( data, map_bag_->resolution() );
  const Eigen::Vector3d origin( center.x(), center.y(), plane.center_plane_z );
  const double plane_z_at_sensor =
      origin.z() + ( sensor.pose.translation().x() - origin.x() ) * plane.gradient_x +
      ( sensor.pose.translation().y() - origin.y() ) * plane.gradient_y;
  if ( sensor.pose.translation().z() < plane_z_at_sensor )
    return false;

  auto map = std::make_shared<Map>( data, origin, map_bag_->resolution(), map_bag_->frame(),
                                    plane.gradient_x, plane.gradient_y );
  const auto transitions = getTransitions( connected_map_patches, MapIndex( block.x0, block.y0 ) );
  {
    auto writer = map_bag_->lockForWrite();
    auto &map_writer = writer->addMap( map );
    map_writer.getLayer( "variance" ).map() = variance;
    for ( const auto &transition : transitions ) {
      map_writer.addTransition( transition );
      auto &target_writer = writer->getWriterForMap( transition.target_map_id );
      target_writer.addTransition(
          MapTransition{ map->id(), transition.target_block, transition.source_block } );
    }
  }

  WavefrontMapData map_data;
  map_data.map = map;
  map_data.offset = MapIndex( block.x0, block.y0 );
  map_data.patches = Grid2D<MapPatch::SharedPtr>( block.rows, block.cols, nullptr );
  map_data.last_update_time = stamp;

  for ( const auto &region_patch : region.patches ) {
    const auto &patch = *region_patch.patch;
    const Eigen::Index row = patch.index.row - block.x0;
    const Eigen::Index col = patch.index.col - block.y0;
    auto &map_patch = map_data.patches( row, col );
    map_patch = std::make_shared<MapPatch>( static_cast<const WavefrontPatch &>( patch ) );
    map_patch->map = map;
  }
  for ( const auto &map_patch : connected_map_patches ) {
    const Eigen::Index row = map_patch->index.row - block.x0;
    const Eigen::Index col = map_patch->index.col - block.y0;
    auto &new_map_patch = map_data.patches( row, col );
    // Only add if there is not already a patch there.
    if ( !new_map_patch ) {
      new_map_patch = std::make_shared<MapPatch>( *map_patch );
      new_map_patch->map = map;
    }
  }
  map_data_.push_back( std::move( map_data ) );
  if ( debug_logger_ ) {
    debug_logger_->logMapCreated(
        MapCreationInfo{ map_data_.back(), region, connected_map_patches, transitions, stamp } );
  }
  return true;
}

void WavefrontIntegrator::addPatchToMap( WavefrontMapData &data, CandidatePatch &patch,
                                         MapIndex index )
{
  data.ensureCapacity( index );
  auto &map_patch = data.patches( index.row, index.col );
  if ( map_patch ) {
    bool merged = mergePatch( *map_patch, patch, map_bag_->resolution(), settings_ );
    map_patch->needs_layer_write |= merged;
  } else {
    map_patch = std::make_shared<MapPatch>( static_cast<const WavefrontPatch &>( patch ) );
    map_patch->map = data.map;
  }
  data.updated = true;
}

void WavefrontIntegrator::loadMaps( const map_bag::clock::time_point &stamp,
                                    const Eigen::AlignedBox3f &bounding_box )
{
  if ( bounding_box.isNull() )
    return;

  auto writer = map_bag_->lockForWrite();
  const double resolution = map_bag_->resolution();
  // Expand the bounding box by one patch size to also load maps that are just outside the bounding box but could still be relevant for integration when creating new overlaps.
  const Eigen::AlignedBox3d expanded_box(
      bounding_box.min().cast<double>() -
          Eigen::Vector3d( settings_.patch_size_m, settings_.patch_size_m, 0 ),
      bounding_box.max().cast<double>() +
          Eigen::Vector3d( settings_.patch_size_m, settings_.patch_size_m, 0 ) );
  for ( const auto &[id, map] : *map_bag_ ) {
    bool already_loaded = false;
    for ( const auto &data : map_data_ ) {
      if ( data.map->id() == id ) {
        already_loaded = true;
        break;
      }
    }
    if ( already_loaded || !map->boundingBox().intersects( expanded_box ) )
      continue;

    WavefrontMapData map_data;
    map_data.map = map;
    const auto idx = computePatchIndex( map->origin().topRows<2>(), patch_size_cells_, resolution );
    const Eigen::Index patch_rows =
        std::ceil( map->rows() / static_cast<double>( patch_size_cells_ ) - 1E-6 );
    const Eigen::Index patch_cols =
        std::ceil( map->cols() / static_cast<double>( patch_size_cells_ ) - 1E-6 );
    map_data.offset = MapIndex( idx.row - patch_rows / 2, idx.col - patch_cols / 2 );
    map_data.patches = Grid2D<MapPatch::SharedPtr>( patch_rows, patch_cols, nullptr );
    {
      const Eigen::Index map_needed_rows = map_data.patches.rows() * patch_size_cells_;
      const Eigen::Index map_needed_cols = map_data.patches.cols() * patch_size_cells_;
      if ( map_needed_rows != map->rows() || map_needed_cols != map->cols() ) {
        Eigen::Index x0 = ( map->rows() - map_needed_rows ) / 2;
        Eigen::Index y0 = ( map->cols() - map_needed_cols ) / 2;
        writer->getWriterForMap( map ).resizeToFit( x0, y0, map_needed_rows, map_needed_cols );
      }
    }

    const auto &map_writer = writer->getWriterForMap( map );
    auto elevation = map_writer.getLayer( "elevation" ).map();
    auto variance = map_writer.getLayer( "variance" ).map();
    size_t coarse_cells = patch_size_cells_ / settings_.coarse_resolution_factor;
    for ( Eigen::Index pc = 0; pc < map_data.patches.cols(); ++pc ) {
      for ( Eigen::Index pr = 0; pr < map_data.patches.rows(); ++pr ) {
        auto map_patch = std::make_shared<MapPatch>();
        map_patch->map = map;
        map_patch->index = MapIndex( map_data.offset.row + pr, map_data.offset.col + pc );
        map_patch->origin.head<2>() = computePatchOrigin( map_patch->index.row, map_patch->index.col,
                                                          patch_size_cells_, resolution )
                                          .cast<double>();
        map_patch->cells = Grid2D<Patch::Cell>( patch_size_cells_, patch_size_cells_ );
        map_patch->coarse_cells = Grid2D<WavefrontPatch::CoarseCell>( coarse_cells, coarse_cells );
        map_patch->clearing_cells =
            Grid2D<MapPatch::ClearingCell>( patch_size_cells_, patch_size_cells_ );
        loadElevation( map_patch->cells,
                       elevation.block( pr * patch_size_cells_, pc * patch_size_cells_,
                                        patch_size_cells_, patch_size_cells_ ) );
        loadVariance( map_patch->cells, variance.block( pr * patch_size_cells_, pc * patch_size_cells_,
                                                        patch_size_cells_, patch_size_cells_ ) );
        map_patch->last_update = map->timestamp();

        updatePatchStatistics( map->timestamp(), *map_patch, settings_, resolution );
        if ( map_patch->percentage_known > 0.0f ) {
          // Only add patch if it has any known cells.
          updatePatchPlane( *map_patch, resolution );
          map_data.patches( pr, pc ) = std::move( map_patch );
        }
      }
    }
    map_data.last_update_time = map->timestamp();
    map_data_.push_back( std::move( map_data ) );
  }
}

void WavefrontIntegrator::checkAndCreateOverlap( const map_bag::clock::time_point &stamp,
                                                 size_t source_map_idx,
                                                 const MapIndex &patch_global_index )
{
}

void WavefrontIntegrator::updateMaps( const Sensor &sensor, const map_bag::clock::time_point &stamp )
{
  auto writer = map_bag_->lockForWrite();
  const auto resolution = map_bag_->resolution();

  // Update the data in the map
  for ( auto &data : map_data_ ) {
    if ( !data.updated && !data.resized )
      continue;

    auto &map_writer = writer->getWriterForMap( data.map );
    map_writer.setTimestamp( stamp );
    if ( data.resized ) {
      Eigen::Index r = data.resize_shift.row * patch_size_cells_;
      Eigen::Index c = data.resize_shift.col * patch_size_cells_;
      map_writer.resizeToFit( r, c, data.patches.rows() * patch_size_cells_,
                              data.patches.cols() * patch_size_cells_ );
    }

    auto &elevation_layer = map_writer.getLayer( "elevation" );
    auto &variance_layer = map_writer.getLayer( "variance" );
    for ( Eigen::Index col = 0; col < data.patches.cols(); ++col ) {
      for ( Eigen::Index row = 0; row < data.patches.rows(); ++row ) {
        auto &patch = data.patches( row, col );
        if ( !patch )
          continue;
        const bool updated = patch->update_count > 0;
        if ( updated ) {
          updatePatchStatistics( stamp, *patch, settings_, resolution );
          updatePatchPlane( *patch, resolution );
        }
        if ( !data.resized && !updated && !patch->needs_layer_write )
          continue;
        elevation_layer.block( row * patch_size_cells_, col * patch_size_cells_, patch_size_cells_,
                               patch_size_cells_ ) = elevationView( patch->cells );
        variance_layer.block( row * patch_size_cells_, col * patch_size_cells_, patch_size_cells_,
                              patch_size_cells_ ) = varianceView( patch->cells );
        patch->needs_layer_write = false;
      }
    }

    hector_math::PlaneEstimationResult plane = {};
    plane.gradient_x = map_writer.gradientX();
    plane.gradient_y = map_writer.gradientY();
    plane.center_plane_z = map_writer.origin().z();
    hector_math::fitPlaneXYRobust( std::as_const( elevation_layer ).map(), plane,
                                   map_bag_->resolution() );
    map_writer.setOrigin( { map_writer.origin().x(), map_writer.origin().y(), plane.center_plane_z } );
    map_writer.setGradientX( plane.gradient_x );
    map_writer.setGradientY( plane.gradient_y );
    data.updated = false;
    data.resized = false;
    data.resize_shift = MapIndex( 0, 0 );
    data.last_update_time = stamp;
  }

  const int max_map_size_patches = settings_.max_map_size / settings_.patch_size_m;
  // Merge maps. mergeMaps() absorbs j into i and removes j's map from the bag, so the erased entry
  // must not be revisited.
  for ( ssize_t i = map_data_.size() - 1; i >= 0; --i ) {
    for ( size_t j = map_data_.size() - 1; j > i; --j ) {
      if ( checkMerge( map_data_[i], map_data_[j], settings_.split_threshold, max_map_size_patches ) ) {
        if ( debug_logger_ )
          debug_logger_->logMapMerge( map_data_[i], map_data_[j], stamp );
        mergeMaps( map_data_[i], map_data_[j], stamp, settings_, *writer );
        map_data_.erase( map_data_.begin() + static_cast<std::ptrdiff_t>( j ) );
      }
    }
  }

  // TODO: Split maps
  // for ( size_t i = 0; i < map_data_.size(); ++i ) {
  //   splitMap( map_data_[i], stamp, *writer );
  // }

  for ( auto it = map_data_.begin(); it != map_data_.end(); ) {
    if ( stamp - it->last_update_time > std::chrono::seconds( settings_.map_idle_timeout ) ) {
      it = map_data_.erase( it );
    } else {
      ++it;
    }
  }
}

} // namespace map_bag::integrators::wavefront
