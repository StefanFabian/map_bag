//
// Created by stefan on 07.08.24.
//

#include "map_bag/edit/map_bag_writer.hpp"
#include "hector_math/iterators/eigen_iterator.h"
#include "map_bag/layers/derived_layer.hpp"
#include "map_bag/math/grid_2d.hpp"
#include "map_bag/math/index.hpp"

namespace map_bag
{
namespace
{
//! Computes the per-cell merge decision over the source footprint placed with its (0,0) cell at
//! (@p row0, @p col0) in the target: take the source's value only where the target is unknown and
//! the source is known. Driven by the elevation layer so every layer folds consistently. Both are
//! writers so the in-progress (uncommitted) edits drive the decision, not stale committed data. The
//! returned grid is sized to the source footprint (source rows x source cols).
Grid2D<bool> computeMergeMask( const MapWriter &target, const MapWriter &source, Eigen::Index row0,
                               Eigen::Index col0 )
{
  const Eigen::Index rows = source.rows();
  const Eigen::Index cols = source.cols();
  const auto target_elevation = target.getLayer( "elevation" ).block( row0, col0, rows, cols );
  const auto &source_elevation = source.getLayer( "elevation" ).map();
  Grid2D<bool> take_from_source( rows, cols );
  for ( const auto &[row, col] : hector_math::EigenIndexIterator( target_elevation ) ) {
    take_from_source( row, col ) = IsUnknownValue( target_elevation( row, col ) ) &&
                                   !IsUnknownValue( source_elevation( row, col ) );
  }
  return take_from_source;
}

//! Folds the writable layers of @p source into @p target, with the source's (0,0) cell landing at
//! (@p row0, @p col0), copying the source's value exactly where @p take_from_source is set. Derived
//! layers recompute from these on commit. @p take_from_source must be sized to the source footprint.
void applyMergeMask( MapWriter &target, const MapWriter &source, Eigen::Index row0,
                     Eigen::Index col0, const Grid2D<bool> &take_from_source )
{
  const Eigen::Index rows = source.rows();
  const Eigen::Index cols = source.cols();
  assert( take_from_source.rows() == rows && take_from_source.cols() == cols &&
          "Merge mask must match the source footprint." );
  for ( const auto &name : source.getWritableLayerNames() ) {
    if ( !target.hasWritableLayer( name ) )
      continue;
    auto destination = target.getLayer( name ).block( row0, col0, rows, cols );
    const auto &source_data = source.getLayer( name ).map();
    for ( const auto &[row, col] : hector_math::EigenIndexIterator( source_data ) ) {
      if ( take_from_source( row, col ) )
        destination( row, col ) = source_data( row, col );
    }
  }
}
} // namespace

MapBagWriter::MapBagWriter( MapBag::SharedPtr map_bag ) : map_bag_( std::move( map_bag ) )
{
  lock_ = std::unique_lock( map_bag_->write_mutex_ );
}

MapBagWriter::~MapBagWriter()
{
  std::unique_lock data_lock( map_bag_->data_mutex_ );
  for ( const auto &[_, writer] : writers_ ) writer->applyChanges();
  for ( const auto &map : maps_to_remove_ ) map_bag_->removeMap( map );
  bool cleared = map_bag_->empty();
  for ( const auto &map : maps_to_add_ ) map_bag_->addMap( map );
  data_lock.unlock();
  lock_.unlock();
  // Trigger update events so the map isn't locked during the update callbacks.
  map_bag_->notifyUpdateBeginListeners();
  writers_.clear(); // Fires each map's plain update, merge targets included.
  // A merge target's change rides its plain update above; here we additionally announce each
  // source's removal as a merge (not the plain deletion below). Emitted in call order so chained
  // merges replay in dependency order.
  for ( const auto &merge : merges_ )
    map_bag_->notifyUpdateListeners(
        MapMergeInformation{ merge.target, merge.source, merge.placement, merge.take_from_source } );
  if ( cleared ) {
    map_bag_->notifyClearListeners();
  } else {
    for ( const auto &map : maps_to_remove_ ) {
      if ( isMergeSource( map ) )
        continue; // Removal is conveyed by the merge notification.
      map_bag_->notifyUpdateListeners( MapDeleteInformation{ .map = map } );
    }
  }
  for ( const auto &map : maps_to_add_ )
    map_bag_->notifyUpdateListeners( MapCreateInformation{ .map = map } );
  map_bag_->notifyUpdateFinishedListeners();
}

MapWriter &MapBagWriter::getWriterForMap( const Map::SharedPtr &map )
{
  // A map queued for removal (including a merge source) must not be edited: its edits would be
  // silently dropped on commit. Reject consistently regardless of how the map is referenced.
  if ( maps_to_remove_.find( map ) != maps_to_remove_.end() ) {
    throw std::invalid_argument( "Map with ID " + map->id() +
                                 " is queued for removal in this writer." );
  }
  auto it = writers_.find( map.get() );
  if ( it == writers_.end() )
    it = writers_.emplace( map.get(), MapWriter::UniquePtr( new MapWriter( map ) ) ).first;
  return *it->second;
}

MapWriter &MapBagWriter::getWriterForMap( const Map::ConstSharedPtr &map )
{
  return getWriterForMap( std::const_pointer_cast<Map>( map ) );
}

const MapWriter &MapBagWriter::getWriterForMap( const Map::ConstSharedPtr &map ) const
{
  return const_cast<MapBagWriter *>( this )->getWriterForMap( map );
}

std::set<Map::SharedPtr>::const_iterator MapBagWriter::findInAddQueue( const std::string &id ) const
{
  return std::find_if( maps_to_add_.begin(), maps_to_add_.end(),
                       [&id]( const Map::SharedPtr &map ) { return map->id() == id; } );
}

bool MapBagWriter::inAddQueue( const std::string &id ) const
{
  return findInAddQueue( id ) != maps_to_add_.end();
}

bool MapBagWriter::inRemoveQueue( const std::string &id ) const
{
  return std::any_of( maps_to_remove_.begin(), maps_to_remove_.end(),
                      [&id]( const Map::SharedPtr &map ) { return map->id() == id; } );
}

Map::SharedPtr MapBagWriter::resolveMap( const std::string &id ) const
{
  auto added = findInAddQueue( id );
  if ( added != maps_to_add_.end() )
    return *added;
  return map_bag_->getMap( id ); // throws std::out_of_range if no such map exists
}

MapWriter &MapBagWriter::getWriterForMap( const std::string &id )
{
  // The SharedPtr overload rejects maps queued for removal.
  return getWriterForMap( resolveMap( id ) );
}

const MapWriter &MapBagWriter::getWriterForMap( const std::string &id ) const
{
  return getWriterForMap( resolveMap( id ) );
}

const MapBag::SharedPtr &MapBagWriter::mapBag() { return map_bag_; }

std::vector<Map::SharedPtr> MapBagWriter::maps()
{
  auto result = std::vector<Map::SharedPtr>();
  result.reserve( map_bag_->size() + maps_to_add_.size() );
  for ( const auto &[_, map] : *map_bag_ ) {
    if ( maps_to_remove_.find( map ) == maps_to_remove_.end() ) {
      result.push_back( map );
    }
  }
  for ( const auto &map : maps_to_add_ ) { result.push_back( map ); }
  return result;
}

std::vector<Map::ConstSharedPtr> MapBagWriter::maps() const
{
  auto result = const_cast<MapBagWriter *>( this )->maps();
  return { result.begin(), result.end() };
}

bool MapBagWriter::hasMap( const std::string &id ) const
{
  if ( inAddQueue( id ) )
    return true;
  if ( !map_bag_->hasMap( id ) )
    return false;
  return !inRemoveQueue( id );
}

MapWriter &MapBagWriter::addMap( const Map::SharedPtr &map )
{
  assert( map->frame() == map_bag_->frame() &&
          "MapBag and added maps should have the same frame!" );
  assert( std::abs( map->resolution() - map_bag_->resolution() ) < 1E-6 &&
          "MapBag and added maps should have the same resolution!" );
  if ( maps_to_remove_.find( map ) != maps_to_remove_.end() ) {
    maps_to_remove_.erase( map );
    return getWriterForMap( map );
  }
  if ( IsMapIdEmpty( map->id() ) ) {
    map_id_t id;
    while ( true ) {
      id = GenerateMapId();
      const bool in_map_bag = map_bag_->maps_.find( id ) != map_bag_->maps_.end();
      if ( !in_map_bag && !inAddQueue( id ) ) {
        break;
      }
    }
    map->_setId( id );
  }
  for ( const auto &layer_provider : map_bag_->layers_ ) {
    if ( !map->hasLayer( layer_provider->name() ) ) {
      // Ensure map has all layers
      map->_addLayer( layer_provider->createLayer( map ) );
    }
  }
  maps_to_add_.insert( map );
  return getWriterForMap( map );
}

Map::SharedPtr MapBagWriter::removeMap( const std::string &id )
{
  auto added = findInAddQueue( id );
  if ( added != maps_to_add_.end() ) {
    Map::SharedPtr result = *added;
    maps_to_add_.erase( added );
    return result;
  }
  Map::SharedPtr result = map_bag_->getMap( id );
  removeMap( result );
  return result;
}

void MapBagWriter::removeMap( const Map::SharedPtr &map )
{
  if ( maps_to_add_.find( map ) != maps_to_add_.end() ) {
    maps_to_add_.erase( map );
    return;
  }
  maps_to_remove_.insert( map );
}

void MapBagWriter::growTargetForMerge( MapWriter &target_writer, const Map::SharedPtr &target,
                                       const MapWriter &source_writer, MapIndex &placement )
{
  const MapIndex placement_before_resize = placement;
  target_writer.resizeToFit( placement.row, placement.col, source_writer.rows(),
                             source_writer.cols() );
  // A low-side resize shifts the target's whole index space (resizeToFit rewrites placement by the
  // same offset). Every merge already recorded against this target holds a pre-shift placement and
  // must be advanced by the same delta.
  const Eigen::Index shift_row = placement.row - placement_before_resize.row;
  const Eigen::Index shift_col = placement.col - placement_before_resize.col;
  if ( shift_row == 0 && shift_col == 0 )
    return;
  for ( auto &merge : merges_ ) {
    if ( merge.target != target )
      continue;
    merge.placement.row += shift_row;
    merge.placement.col += shift_col;
  }
}

void MapBagWriter::mergeMap( const Map::SharedPtr &target, const Map::SharedPtr &source )
{
  MapWriter &target_writer = getWriterForMap( target );
  MapWriter &source_writer = getWriterForMap( source );
  // Re-open the target in case an earlier merge in this scope froze it
  target_writer.setReadOnly( false );

  MapIndex placement = math::computeOffset(
      source_writer.origin2D(), source_writer.rows(), source_writer.cols(),
      target_writer.origin2D(), target_writer.rows(), target_writer.cols(), source->resolution() );
  growTargetForMerge( target_writer, target, source_writer, placement );
  Grid2D<bool> mask = computeMergeMask( target_writer, source_writer, placement.row, placement.col );
  applyMergeMask( target_writer, source_writer, placement.row, placement.col, mask );
  merges_.push_back( PendingMerge{ target, source, placement, std::move( mask ) } );
  removeMap( source );

  // Freeze the merged maps' layer data.
  target_writer.setReadOnly( true );
  source_writer.setReadOnly( true );
}

void MapBagWriter::mergeMap( const std::string &target_id, const std::string &source_id )
{
  mergeMap( resolveMap( target_id ), resolveMap( source_id ) );
}

void MapBagWriter::mergeMap( const Map::SharedPtr &target, const Map::SharedPtr &source,
                             MapIndex placement, const Grid2D<bool> &take_from_source )
{
  // Replay a merge with externally supplied placement and mask.
  MapWriter &target_writer = getWriterForMap( target );
  MapWriter &source_writer = getWriterForMap( source );
  // Re-open the target in case an earlier merge in this scope froze it
  target_writer.setReadOnly( false );

  growTargetForMerge( target_writer, target, source_writer, placement );
  applyMergeMask( target_writer, source_writer, placement.row, placement.col, take_from_source );
  merges_.push_back( PendingMerge{ target, source, placement, take_from_source } );
  removeMap( source );

  // Freeze the merged maps' layer data.
  target_writer.setReadOnly( true );
  source_writer.setReadOnly( true );
}

void MapBagWriter::mergeMap( const std::string &target_id, const std::string &source_id,
                             const MapIndex &placement, const Grid2D<bool> &take_from_source )
{
  mergeMap( resolveMap( target_id ), resolveMap( source_id ), placement, take_from_source );
}

bool MapBagWriter::isMergeSource( const Map::SharedPtr &map ) const
{
  return std::any_of( merges_.begin(), merges_.end(),
                      [&]( const PendingMerge &m ) { return m.source.get() == map.get(); } );
}

void MapBagWriter::clear()
{
  for ( const auto &[_, map] : *map_bag_ ) { removeMap( map ); }
}

bool MapBagWriter::empty() const
{
  return map_bag_->size() - maps_to_remove_.size() + maps_to_add_.size() == 0;
}

void MapBagWriter::addLayer( const MapBagLayer::SharedPtr &layer )
{
  map_bag_->addLayerWithoutLock( layer );
}

void MapBagWriter::updateDerivedLayerParameters( const std::string &name,
                                                 const DerivedLayerParameters &parameters )
{
  auto it = std::find_if( map_bag_->layers_.begin(), map_bag_->layers_.end(),
                          [&]( const auto &layer ) { return layer->name() == name; } );
  if ( it == map_bag_->layers_.end() ) {
    throw std::invalid_argument( "Layer " + name + " does not exist." );
  }
  auto layer = std::dynamic_pointer_cast<DerivedMapBagLayer>( *it );
  if ( layer == nullptr ) {
    throw std::invalid_argument( "Layer " + name +
                                 " does not implement the DerivedMapBagLayer interface." );
  }
  layer->updateParameters( parameters );
  for ( const auto &[_, map] : *map_bag_ ) {
    // Skip maps queued for removal (including merge sources): getWriterForMap rejects them and
    // their edits would be dropped on commit anyway.
    if ( maps_to_remove_.find( map ) != maps_to_remove_.end() )
      continue;
    auto &writer = getWriterForMap( map );
    writer.updateDerivedLayerParameters( name, parameters );
  }
  for ( const auto &map : maps_to_add_ ) {
    auto &writer = getWriterForMap( map );
    writer.updateDerivedLayerParameters( name, parameters );
  }
}

} // namespace map_bag
