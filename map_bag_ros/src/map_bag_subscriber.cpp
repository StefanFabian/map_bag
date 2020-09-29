//
// Created by stefan on 24.04.24.
//

#include "map_bag_ros/map_bag_subscriber.hpp"
#include "./logging.hpp"
#include "map_bag_ros/message_conversions/map.hpp"

#include <map_bag/edit/map_bag_writer.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace map_bag_msgs::srv;
using namespace map_bag_msgs::msg;
using namespace std::literals::chrono_literals;

namespace map_bag_ros
{
namespace
{
//! Empty layer provider that does not create any layers. This will be done by the subscriber.
class EmptyLayerProvider : public map_bag::MapBagLayer
{
public:
  explicit EmptyLayerProvider( std::string name ) : MapBagLayer( std::move( name ) ) { }

  map_bag::LayerBase::SharedPtr createLayer( const std::shared_ptr<const map_bag::Map> & ) override
  {
    return nullptr;
  }
};

std::string idToString( const std::array<uint64_t, 4> &id )
{
  std::stringstream ss;
  ss << std::hex;
  for ( const auto &i : id ) ss << i;
  return ss.str();
}

//! True if applying @p entry would write layer data into a map that an earlier merge in this writer
//! froze. Both a change and a (chained) merge fold into entry.map.id; doing so after a merge would
//! throw and a recorded merge's placement could go stale under a resize. The caller commits and
//! reopens first so the frozen map becomes editable and its merge is announced at its true geometry.
bool writesToFrozenMap( const MapBagUpdateEntry &entry, const map_bag::MapBagWriter &writer )
{
  switch ( entry.type ) {
  case MapBagUpdateEntry::MAP_CHANGED:
  case MapBagUpdateEntry::MAP_MERGED:
    if ( !writer.hasMap( entry.map.id ) )
      return false;
    return writer.getWriterForMap( entry.map.id ).isReadOnly();
  default:
    return false;
  }
}
} // namespace

MapBagSubscriber::MapBagSubscriber(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph,
    rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_services,
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics, const std::string &ns )
    : ns_( node_topics->resolve_topic_name( ns ) ), is_reloading_( true )
{
  get_map_bag_client_ =
      rclcpp::create_client<GetMapBag>( node_base, node_graph, node_services, ns_ + "/get_map_bag" );
  map_bag_update_sub_ = rclcpp::create_subscription<MapBagUpdate>(
      node_parameters, node_topics, ns_ + "/update", rclcpp::QoS( 100 ).reliable(),
      [this]( const MapBagUpdate::ConstSharedPtr &msg ) { onMapBagUpdate( msg ); } );

  init_thread_ = std::thread( [this]() {
    while ( !get_map_bag_client_->wait_for_service( 50ms ) ) {
      if ( is_destructing_ )
        return;
    }

    // Reload async to not block executor
    const auto req = std::make_shared<GetMapBag::Request>();
    reload_future_ = std::make_unique<ReloadFuture>( get_map_bag_client_->async_send_request(
        req, [this]( rclcpp::Client<GetMapBag>::SharedFuture response ) {
          processMapBag( response.get() );
          MBR_LOG_DEBUG( "Map bag on '%s' received.", ns_.c_str() );
        } ) );
  } );
}

MapBagSubscriber::~MapBagSubscriber()
{
  get_map_bag_client_->prune_pending_requests();
  is_destructing_ = true;
  init_thread_.join();
  get_map_bag_client_.reset();
}

const std::string &MapBagSubscriber::ns() const { return ns_; }

void MapBagSubscriber::onMapBagUpdate( const MapBagUpdate::ConstSharedPtr &update )
{
  std::lock_guard update_lock( update_mutex );
  if ( is_reloading_ ) {
    update_queue_.push_back( update );
    return;
  }
  processMapBagUpdate( *update );
}

void MapBagSubscriber::processMapBagUpdate( const MapBagUpdate &update )
{
  MBR_LOG_DEBUG( "Processing update with %zu entries, index %ld. Internal counter expects %ld.",
                 update.entries.size(), update.update_index, update_counter_ + 1 );
  if ( update.publisher_id != publisher_id_ ) {
    // Publisher changed.
    MBR_LOG_WARN( "Publisher ID changed from %s to %s. "
                  "Multiple publishers with the same namespace are not supported!\n"
                  "Reloading map bag...",
                  idToString( publisher_id_ ).c_str(), idToString( update.publisher_id ).c_str() );
    reloadMap();
    return;
  }
  // Might be old update that was queued before we received the map
  if ( update.update_index <= update_counter_ ) {
    MBR_LOG_DEBUG( "Received update index %ld is less than or equal to current %ld. Ignoring.",
                   update.update_index, update_counter_ );
    return;
  }
  int64_t expected_index = update_counter_ + 1;
  if ( update.update_index != expected_index ) {
    // If update index doesn't match, we need to reload the map as we have lost update messages.
    MBR_LOG_WARN( "Update index (%ld) does not match expected (%ld)! Possibly lost messages. "
                  "Reloading map bag...",
                  update.update_index, expected_index );
    reloadMap();
    return;
  }
  map_bag::MapBagWriter::UniquePtr writer = map_bag_->lockForWrite();
  for ( const auto &entry : update.entries ) {
    if ( writesToFrozenMap( entry, *writer ) ) {
      // Map merges and splits prohibit further changes to the involved maps until the changes are
      // applied. If the map was frozen, we commit changes and create a new writer.
      writer.reset();
      writer = map_bag_->lockForWrite();
    }
    applyEntry( entry, *writer );
  }
  writer.reset();
  update_counter_ = update.update_index;
}

void MapBagSubscriber::applyEntry( const MapBagUpdateEntry &entry, map_bag::MapBagWriter &writer )
{
  switch ( entry.type ) {
  case MapBagUpdateEntry::NEW_PUBLISHER:
    break; // Nothing to do, this is handled earlier
  case MapBagUpdateEntry::MAP_CREATED: {
    if ( writer.hasMap( entry.map.id ) ) {
      MBR_LOG_WARN( "Received MAP_CREATED for map %s that already exists. Ignoring.",
                    entry.map.id.c_str() );
      break;
    }
    writer.addMap( message_conversions::msgToMap( entry.map ) );
    break;
  }
  case MapBagUpdateEntry::MAP_DELETED:
    if ( !writer.hasMap( entry.map.id ) ) {
      MBR_LOG_WARN( "Received MAP_DELETED for map %s that does not exist. Ignoring.",
                    entry.map.id.c_str() );
      break;
    }
    writer.removeMap( entry.map.id );
    break;
  case MapBagUpdateEntry::MAP_BAG_CLEARED:
    writer.clear();
    break;
  case MapBagUpdateEntry::MAP_CHANGED: {
    if ( !writer.hasMap( entry.map.id ) ) {
      // getWriterForMap would throw for an absent or removal-queued map and escape the executor.
      MBR_LOG_WARN( "Received MAP_CHANGED for map %s that does not exist. Ignoring.",
                    entry.map.id.c_str() );
      break;
    }
    auto &map_writer = writer.getWriterForMap( entry.map.id );
    map_writer.setTimestamp( map_bag::clock::time_point(
        std::chrono::nanoseconds( rclcpp::Time( entry.map.header.stamp ).nanoseconds() ) ) );
    if ( entry.new_rows != map_writer.rows() || entry.new_cols != map_writer.cols() ) {
      Eigen::Index first_row = -entry.row_offset;
      Eigen::Index first_col = -entry.col_offset;
      map_writer.resizeToFit( first_row, first_col, entry.new_rows, entry.new_cols );
    }
    map_writer.setGradientX( entry.map.gradient_x );
    map_writer.setGradientY( entry.map.gradient_y );
    map_writer.setOrigin( hector_math::msgToVector<double>( entry.map.origin ) );
    for ( const auto &layer : entry.map.layers ) {
      auto &layer_writer = map_writer.getLayer( layer.name );
      hector_math::GridMapf decoded = message_conversions::decodeLayerData( layer );
      layer_writer.block( layer.update_offset_row, layer.update_offset_col, layer.rows,
                          layer.cols ) = decoded;
    }
    break;
  }
  case MapBagUpdateEntry::MAP_MERGED: {
    const auto &source_id = entry.merge_source_id;
    if ( !writer.hasMap( entry.map.id ) ) {
      MBR_LOG_WARN(
          "Received MAP_MERGED for target map %s that does not exist. Removing source only.",
          entry.map.id.c_str() );
      if ( writer.hasMap( source_id ) )
        writer.removeMap( source_id );
      break;
    }
    if ( !writer.hasMap( source_id ) ) {
      MBR_LOG_WARN( "Received MAP_MERGED source %s that does not exist. Ignoring.",
                    source_id.c_str() );
      break;
    }
    // The target was already grown and filled by its preceding MAP_CHANGED. Mirror the merge by folding
    // the source's layers into the target, which copies any extra layers this node maintains locally that
    // the publisher never sent, then drops the source. Placement and the (bit-packed) take-mask are taken
    // verbatim from the entry so this node's extra layers cannot diverge from the publisher's.
    const map_bag::MapIndex placement( entry.row_offset, entry.col_offset );
    const Eigen::Index mask_rows = entry.new_rows;
    const Eigen::Index mask_cols = entry.new_cols;
    const Eigen::Index cell_count = mask_rows * mask_cols;
    if ( entry.merge_mask.size() != static_cast<size_t>( ( cell_count + 7 ) / 8 ) ) {
      MBR_LOG_WARN(
          "MAP_MERGED mask size %zu does not match footprint %ldx%ld for target %s. Ignoring.",
          entry.merge_mask.size(), static_cast<long>( mask_rows ), static_cast<long>( mask_cols ),
          entry.map.id.c_str() );
      break;
    }
    // The preceding MAP_CHANGED must have grown the target to the placement's frame. A placement that
    // does not fit means a malformed or out-of-order message: the target's geometry diverged from the
    // publisher's, so drop the merge rather than fold against a desynced map. (mergeMap would grow the
    // target to fit, but that geometry would no longer match the publisher's, compounding the desync.)
    const auto &target_writer = writer.getWriterForMap( entry.map.id );
    if ( placement.row < 0 || placement.col < 0 || placement.row + mask_rows > target_writer.rows() ||
         placement.col + mask_cols > target_writer.cols() ) {
      MBR_LOG_ERROR(
          "MAP_MERGED placement (%ld,%ld)+%ldx%ld does not fit target %s (%ldx%ld). Ignoring.",
          static_cast<long>( placement.row ), static_cast<long>( placement.col ),
          static_cast<long>( mask_rows ), static_cast<long>( mask_cols ), entry.map.id.c_str(),
          static_cast<long>( target_writer.rows() ), static_cast<long>( target_writer.cols() ) );
      break;
    }
    // Unpack the bit-packed mask (bit i = row * cols + col, LSB first), matching the publisher.
    map_bag::Grid2D<bool> take_from_source( mask_rows, mask_cols );
    size_t bit_index = 0;
    for ( const auto &[row, col] : map_bag::Grid2DIndexIterator( take_from_source ) ) {
      take_from_source( row, col ) =
          ( entry.merge_mask[static_cast<size_t>( bit_index / 8 )] >> ( bit_index % 8 ) ) & 1u;
      ++bit_index;
    }
    writer.mergeMap( entry.map.id, source_id, placement, take_from_source );
    break;
  }
  default:
    MBR_LOG_WARN( "Unknown type '%d' received for MapBagUpdateEntry!", entry.type );
  }
}

void MapBagSubscriber::processMapBag( const GetMapBag::Response::ConstSharedPtr &response )
{
  MBR_LOG_DEBUG( "Map received. Waiting for lock." );
  std::lock_guard update_lock( update_mutex );
  MBR_LOG_DEBUG( "Locked. Processing map bag." );
  const auto map_bag = message_conversions::msgToMapBag( response->map_bag );
  publisher_id_ = response->publisher_id;
  if ( !map_bag_ ) {
    map_bag_ = map_bag;
  } else {
    map_bag::MapBagWriter::UniquePtr writer = map_bag_->lockForWrite();
    // Remove all maps
    writer->clear();
    // Add maps of received map
    for ( const auto &[_, map] : *map_bag ) { writer->addMap( map ); }
  }
  // TODO Remove layers that are not in the new map bag
  for ( const auto &layer : response->map_bag.layers ) {
    if ( map_bag_->hasLayer( layer ) )
      continue;
    map_bag_->addLayer( std::make_shared<EmptyLayerProvider>( layer ) );
  }
  update_counter_ = response->map_bag.update_index;
  MBR_LOG_DEBUG( "Map bag processed. Processing queued updates." );
  // Process all queued updates
  for ( const auto &update : update_queue_ ) {
    if ( update->publisher_id != publisher_id_ )
      continue; // Skip updates from old publishers
    processMapBagUpdate( *update );
  }
  update_queue_.clear();
  reload_condition_.notify_all();
  is_reloading_ = false;
}

bool MapBagSubscriber::wait( const std::chrono::milliseconds &timeout ) const
{
  std::unique_lock update_lock( update_mutex );
  if ( !is_reloading_ )
    return true;
  if ( timeout.count() == -1 ) {
    reload_condition_.wait( update_lock );
    return true;
  }
  return reload_condition_.wait_for( update_lock, timeout ) == std::cv_status::no_timeout;
}

MapBagSubscriber::Status MapBagSubscriber::status() const
{
  if ( map_bag_ == nullptr )
    return LOADING;
  return is_reloading_ ? RELOADING : OK;
}

void MapBagSubscriber::reloadMap()
{
  // This method is always called in an update callback, so we don't need to lock the mutex here
  if ( is_reloading_ )
    return;
  is_reloading_ = true;
  // Reload async to not block executor
  const auto req = std::make_shared<GetMapBag::Request>();
  reload_future_ = std::make_unique<ReloadFuture>( get_map_bag_client_->async_send_request(
      req, [this]( rclcpp::Client<GetMapBag>::SharedFuture response ) {
        processMapBag( response.get() );
        MBR_LOG_WARN( "Map bag reloaded." );
      } ) );
}
} // namespace map_bag_ros
