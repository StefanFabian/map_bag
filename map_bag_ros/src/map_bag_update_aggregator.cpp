//
// Created by Stefan Fabian on 13.06.26.
//

#include "map_bag_ros/map_bag_update_aggregator.hpp"
#include "./logging.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

using namespace map_bag_msgs::msg;

namespace map_bag_ros
{
namespace
{
std::vector<MapBagUpdateEntry>::iterator findPendingMapEntry( std::vector<MapBagUpdateEntry> &entries,
                                                              int8_t type, const std::string &map_id )
{
  return std::find_if( entries.begin(), entries.end(), [&]( const auto &entry ) {
    return entry.type == type && entry.map.id == map_id;
  } );
}

size_t mapChangedPayloadSize( const MapBagUpdateEntry &entry )
{
  size_t result = 0;
  for ( const auto &layer : entry.map.layers ) { result += layer.data.size(); }
  return result;
}
} // namespace

MapBagUpdateAggregator::MapBagUpdateAggregator( map_bag::MapBag::ConstSharedPtr map,
                                                std::set<std::string> layers )
    : map_bag_( std::move( map ) ), layers_( std::move( layers ) )
{
}

void MapBagUpdateAggregator::queue( MapBagUpdateEntry entry )
{
  switch ( entry.type ) {
  case MapBagUpdateEntry::MAP_BAG_CLEARED:
    pending_.clear();
    stale_creates_.clear();
    pending_.push_back( std::move( entry ) );
    return;
  case MapBagUpdateEntry::MAP_CREATED: {
    // Defensive: a delete between two creates always cancels the first create, so this branch
    // should be unreachable.
    auto existing_create =
        findPendingMapEntry( pending_, MapBagUpdateEntry::MAP_CREATED, entry.map.id );
    if ( existing_create != pending_.end() ) {
      stale_creates_.erase( entry.map.id );
      *existing_create = std::move( entry );
      return;
    }
    pending_.push_back( std::move( entry ) );
    return;
  }
  case MapBagUpdateEntry::MAP_DELETED: {
    // Pending changes for the map are obsolete once it's deleted.
    pending_.erase( std::remove_if( pending_.begin(), pending_.end(),
                                    [&]( const auto &pending ) {
                                      return pending.type == MapBagUpdateEntry::MAP_CHANGED &&
                                             pending.map.id == entry.map.id;
                                    } ),
                    pending_.end() );
    auto existing_create =
        findPendingMapEntry( pending_, MapBagUpdateEntry::MAP_CREATED, entry.map.id );
    if ( existing_create != pending_.end() ) {
      // Created and deleted within the same window; the subscriber never saw the create, so the
      // two cancel out and there is nothing to send.
      stale_creates_.erase( entry.map.id );
      pending_.erase( existing_create );
      return;
    }
    const bool has_clear = std::any_of( pending_.begin(), pending_.end(), []( const auto &pending ) {
      return pending.type == MapBagUpdateEntry::MAP_BAG_CLEARED;
    } );
    if ( has_clear )
      return; // The pending clear already removes this map.
    pending_.push_back( std::move( entry ) );
    return;
  }
  case MapBagUpdateEntry::MAP_CHANGED:
    queueMapChanged( std::move( entry ) );
    return;
  case MapBagUpdateEntry::MAP_MERGED: {
    const bool has_clear = std::any_of( pending_.begin(), pending_.end(), []( const auto &pending ) {
      return pending.type == MapBagUpdateEntry::MAP_BAG_CLEARED;
    } );
    if ( has_clear )
      return; // The pending clear (and the following recreate) already covers the merge.
    // Append as-is: a merge removes its source maps and must stay ordered relative to the base
    // updates that precede it, so it is never coalesced.
    pending_.push_back( std::move( entry ) );
    return;
  }
  default:
    pending_.push_back( std::move( entry ) );
  }
}

void MapBagUpdateAggregator::queueMapChanged( MapBagUpdateEntry entry )
{
  auto pending_create = findPendingMapEntry( pending_, MapBagUpdateEntry::MAP_CREATED, entry.map.id );
  if ( pending_create != pending_.end() ) {
    // The pending create's full snapshot is outdated now. Re-snapshotting on every change is
    // wasteful, so defer the refresh until the buffer is actually published.
    stale_creates_.insert( entry.map.id );
    return;
  }

  // Only the last pending change for this map is a merge candidate. Merging re-fetches current
  // map data, so writing it into an entry that is applied before a later overlapping change
  // would let that later entry overwrite newer with older data on the subscriber. It also
  // guarantees the new change's resize offsets are relative to the candidate's frame.
  // A pending MAP_MERGED for this map acts as a barrier: a later change must stay after it (the merge
  // grows/absorbs the map), so it must not be coalesced into a base change that precedes the merge.
  auto last_relevant = std::find_if( pending_.rbegin(), pending_.rend(), [&]( const auto &pending ) {
    return pending.map.id == entry.map.id && ( pending.type == MapBagUpdateEntry::MAP_CHANGED ||
                                               pending.type == MapBagUpdateEntry::MAP_MERGED );
  } );
  if ( last_relevant != pending_.rend() && last_relevant->type == MapBagUpdateEntry::MAP_CHANGED ) {
    auto last_pending_change = last_relevant;
    MapBagUpdateEntry merged_entry = *last_pending_change;
    if ( mergeMapChangedLayers( merged_entry, entry ) ) {
      const size_t merged_payload_size = mapChangedPayloadSize( merged_entry );
      // A separate entry also costs header, origin, gradients, id and per-layer metadata.
      constexpr size_t SEPARATE_ENTRY_OVERHEAD = 128;
      const size_t separate_payload_size = mapChangedPayloadSize( *last_pending_change ) +
                                           mapChangedPayloadSize( entry ) + SEPARATE_ENTRY_OVERHEAD;
      if ( merged_payload_size <= separate_payload_size ) {
        *last_pending_change = std::move( merged_entry );
        return;
      }
    }
  }

  pending_.push_back( std::move( entry ) );
}

std::vector<MapBagUpdateEntry> MapBagUpdateAggregator::takePending()
{
  for ( const auto &id : stale_creates_ ) {
    auto pending_create = findPendingMapEntry( pending_, MapBagUpdateEntry::MAP_CREATED, id );
    if ( pending_create == pending_.end() )
      continue;
    // Refresh fails only if the map vanished; the entry then keeps its older snapshot which is
    // as good as it gets.
    refreshMapCreatedEntry( *pending_create );
  }
  stale_creates_.clear();

  std::vector<MapBagUpdateEntry> entries = std::move( pending_ );
  pending_.clear();
  return entries;
}

bool MapBagUpdateAggregator::refreshMapCreatedEntry( MapBagUpdateEntry &entry ) const
{
  try {
    entry.map = message_conversions::mapToMapMsg( map_bag_->getMap( entry.map.id ), layers_ );
    return true;
  } catch ( const std::out_of_range & ) {
    MBR_LOG_WARN( "Could not refresh pending MAP_CREATED for missing map %s", entry.map.id.c_str() );
    return false;
  }
}

bool MapBagUpdateAggregator::mergeMapChangedLayers( MapBagUpdateEntry &pending,
                                                    const MapBagUpdateEntry &entry ) const
{
  try {
    const auto &map = map_bag_->getMap( pending.map.id );
    pending.map.header = entry.map.header;
    pending.map.origin = entry.map.origin;
    pending.map.gradient_x = entry.map.gradient_x;
    pending.map.gradient_y = entry.map.gradient_y;
    pending.map.rows = entry.map.rows;
    pending.map.cols = entry.map.cols;
    // Resizes are grow-only, so two of them compose into a single grow: the offsets add up and
    // the newer size wins. The pending layer blocks just shift into the grown frame, their data
    // is unchanged by the grow. Offsets are aligned to the max resolution factor, so the
    // division is exact for lower-resolution layers.
    if ( entry.row_offset != 0 || entry.col_offset != 0 ) {
      for ( auto &pending_layer : pending.map.layers ) {
        const auto map_layer = map->getLayer( pending_layer.name );
        if ( !map_layer )
          continue;
        const int rf = map_layer->resolutionFactor();
        pending_layer.update_offset_row += entry.row_offset / rf;
        pending_layer.update_offset_col += entry.col_offset / rf;
      }
    }
    pending.row_offset += entry.row_offset;
    pending.col_offset += entry.col_offset;
    pending.new_rows = entry.new_rows;
    pending.new_cols = entry.new_cols;

    for ( const auto &layer : entry.map.layers ) {
      auto pending_layer =
          std::find_if( pending.map.layers.begin(), pending.map.layers.end(),
                        [&]( const auto &item ) { return item.name == layer.name; } );
      if ( pending_layer == pending.map.layers.end() ) {
        pending.map.layers.push_back( layer );
        continue;
      }

      const int32_t row_start = std::min( pending_layer->update_offset_row, layer.update_offset_row );
      const int32_t col_start = std::min( pending_layer->update_offset_col, layer.update_offset_col );
      const int32_t row_end = std::max( pending_layer->update_offset_row + pending_layer->rows,
                                        layer.update_offset_row + layer.rows );
      const int32_t col_end = std::max( pending_layer->update_offset_col + pending_layer->cols,
                                        layer.update_offset_col + layer.cols );

      const auto map_layer = map->getLayer( layer.name );
      if ( !map_layer )
        continue;
      *pending_layer = message_conversions::mapLayerBlockToMsg(
          layer.name, map_layer->resolution(),
          map_layer->data().block( row_start, col_start, row_end - row_start, col_end - col_start ),
          row_start, col_start );
    }
  } catch ( const std::out_of_range & ) {
    MBR_LOG_WARN( "Could not merge pending MAP_CHANGED for missing map %s", pending.map.id.c_str() );
    return false;
  }
  return true;
}
} // namespace map_bag_ros
