//
// Created by stefan on 24.04.24.
//

#include "map_bag_ros/map_bag_publisher.hpp"
#include "./logging.hpp"
#include "map_bag_ros/message_conversions/map.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_service.hpp>
#include <rclcpp/create_timer.hpp>

using namespace map_bag_msgs::srv;
using namespace map_bag_msgs::msg;

namespace map_bag_ros
{
namespace
{
std::chrono::steady_clock::duration publishPeriodFromRate( double max_update_rate )
{
  if ( max_update_rate <= 0.0 )
    return std::chrono::steady_clock::duration::zero();

  auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>( 1.0 / max_update_rate ) );
  return std::max( period, std::chrono::steady_clock::duration( 1 ) );
}
} // namespace

MapBagPublisher::MapBagPublisher(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base,
    rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_services,
    rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers,
    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters,
    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics,
    rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger, const std::string &ns,
    const map_bag::MapBag::ConstSharedPtr &map, const std::set<std::string> &layers,
    const message_conversions::CompressionSettings &compression, double max_update_rate )
    : map_bag::MapBagListener( map ), layers_( layers ), compression_settings_( compression ),
      aggregator_( map, layers ), clock_( std::move( clock ) ),
      ns_( node_topics->resolve_topic_name( ns ) )
{
  if ( !std::isfinite( max_update_rate ) ) {
    RCLCPP_WARN( logger,
                 "Invalid max update rate %f for MapBagPublisher '%s'. "
                 "Falling back to %.1f Hz.",
                 max_update_rate, ns_.c_str(), DEFAULT_MAX_UPDATE_RATE );
    max_update_rate = DEFAULT_MAX_UPDATE_RATE;
  }
  update_publish_period_ = publishPeriodFromRate( max_update_rate );

  std::unique_lock lock( publish_mutex_ );
  // Messages are published as a unique_ptr so the middleware can hand them off via intra-process
  // comms.
  update_publisher_ = rclcpp::create_publisher<MapBagUpdate>(
      node_parameters, node_topics, ns_ + "/update", rclcpp::QoS( 100 ).reliable() );
  map_bag_service_ =
      rclcpp::create_service<GetMapBag>( node_base, node_services, ns_ + "/get_map_bag",
                                         std::bind( &MapBagPublisher::onMapBagRequest, this,
                                                    std::placeholders::_1, std::placeholders::_2 ),
                                         rclcpp::ServicesQoS(), nullptr );
  if ( update_publish_period_ > std::chrono::steady_clock::duration::zero() ) {
    // Throttle on a steady clock to rate-limit traffic in real time, matching the previous
    // wall-timer behaviour independent of the node clock (e.g. when sim time is used).
    auto steady_clock = std::make_shared<rclcpp::Clock>( RCL_STEADY_TIME );
    update_publish_timer_ =
        rclcpp::create_timer( node_base, node_timers, std::move( steady_clock ),
                              rclcpp::Duration( update_publish_period_ ), [this]() {
                                std::unique_lock lock( publish_mutex_ );
                                if ( shutting_down_ )
                                  return;
                                publishPendingUpdate( std::chrono::steady_clock::now() );
                              } );
  }
  MBR_LOG_DEBUG( "Created MapBagPublisher with namespace %s", ns_.c_str() );
  publisher_id_[0] = std::hash<std::string>{}( node_base->get_fully_qualified_name() );
  publisher_id_[1] = clock_->now().nanoseconds();
  // Fill other two fields with random uint64_t values
  std::random_device rd;
  std::mt19937_64 gen( rd() );
  std::uniform_int_distribution<uint64_t> dis;
  publisher_id_[2] = dis( gen );
  publisher_id_[3] = dis( gen );
  // Announce new publisher
  MapBagUpdateEntry entry;
  entry.type = MapBagUpdateEntry::NEW_PUBLISHER;
  std::vector<MapBagUpdateEntry> entries;
  entries.push_back( std::move( entry ) );
  publishUpdateMessage( std::move( entries ) );
}

MapBagPublisher::~MapBagPublisher()
{
  std::unique_lock lock( publish_mutex_ );
  // Block any timer callback that is already waiting on the mutex from touching members that are
  // about to be destroyed. Any remaining updates are not worth publishing at this point anyway.
  shutting_down_ = true;
  if ( update_publish_timer_ )
    update_publish_timer_->cancel();
  lock.unlock();
  RCLCPP_DEBUG( rclcpp::get_logger( "map_bag_ros" ), "Destroying MapBagPublisher with namespace %s",
                ns_.c_str() );
}

const std::string &MapBagPublisher::ns() const { return ns_; }

size_t MapBagPublisher::get_subscription_count() const
{
  return update_publisher_->get_subscription_count();
}

bool MapBagPublisher::onMapBagRequest( const GetMapBag::Request::SharedPtr &,
                                       const GetMapBag::Response::SharedPtr &resp )
{
  std::unique_lock lock( publish_mutex_ );
  auto bag_lock = mapBag()->lockForRead();
  resp->publisher_id = publisher_id_;
  // Flush queued updates before taking the snapshot. Otherwise changes arriving after the
  // snapshot would keep merging into the still-pending message whose index the subscriber
  // already considers seen, and they would be silently dropped on that subscriber.
  flushPendingUpdate( std::chrono::steady_clock::now() );
  std::set<std::string> layers = layers_;
  if ( layers.empty() ) {
    const auto &names = mapBag()->getLayerNames();
    layers.insert( names.begin(), names.end() );
  }
  resp->map_bag =
      message_conversions::mapBagToMapBagMsg( this->mapBag(), layers, compression_settings_ );
  resp->map_bag.update_index = update_counter_;
  return true;
}

namespace
{
bool hasRelevantUpdate( const map_bag::MapUpdateInformation &information,
                        const std::set<std::string> &layers )
{
  return layers.empty()
             ? true
             : std::any_of( information.layer_updates.begin(), information.layer_updates.end(),
                            [&layers]( const auto &layer_update ) {
                              return layer_update.layer->name() == "elevation" ||
                                     layers.find( layer_update.layer->name() ) != layers.end();
                            } );
}
} // namespace

void MapBagPublisher::onUpdateBegin() noexcept
{
  std::unique_lock lock( publish_mutex_ );
  updating_ = true;
  update_buffer_.clear();
}

void MapBagPublisher::onUpdateFinished() noexcept
{
  std::unique_lock lock( publish_mutex_ );
  auto bag_lock = mapBag()->lockForRead();
  updating_ = false;
  if ( update_buffer_.empty() )
    return;

  std::vector<MapBagUpdateEntry> entries = std::move( update_buffer_ );
  update_buffer_.clear();
  publishUpdates( std::move( entries ) );
}

// Requires publish_mutex_ to be held by the caller.
void MapBagPublisher::publishUpdate( MapBagUpdateEntry entry )
{
  if ( updating_ ) {
    update_buffer_.push_back( std::move( entry ) );
    return;
  }
  std::vector<MapBagUpdateEntry> entries;
  entries.push_back( std::move( entry ) );
  publishUpdates( std::move( entries ) );
}

// Requires publish_mutex_ to be held by the caller.
void MapBagPublisher::publishUpdates( std::vector<MapBagUpdateEntry> entries )
{
  for ( auto &entry : entries ) { aggregator_.queue( std::move( entry ) ); }
  publishPendingUpdate( std::chrono::steady_clock::now() );
}

// Requires publish_mutex_ to be held by the caller.
void MapBagPublisher::publishPendingUpdate( std::chrono::steady_clock::time_point now )
{
  if ( !canPublishUpdateNow( now ) )
    return;
  flushPendingUpdate( now );
}

// Requires publish_mutex_ to be held by the caller. Publishes the pending buffer immediately,
// ignoring the rate limit.
void MapBagPublisher::flushPendingUpdate( std::chrono::steady_clock::time_point now )
{
  if ( aggregator_.empty() )
    return;
  auto lock = mapBag()->lockForRead();
  publishUpdateMessage( aggregator_.takePending() );
  last_update_publish_time_ = now;
  if ( update_publish_timer_ )
    update_publish_timer_->reset();
}

// Requires publish_mutex_ to be held by the caller.
void MapBagPublisher::publishUpdateMessage( std::vector<MapBagUpdateEntry> entries )
{
  // The aggregator buffers layer data uncompressed; compress it here as the final transport step.
  for ( auto &entry : entries ) {
    for ( auto &layer : entry.map.layers ) {
      message_conversions::compressLayerData( layer,
                                              compression_settings_.configForLayer( layer.name ) );
    }
  }
  auto msg = std::make_unique<MapBagUpdate>();
  msg->header.stamp = clock_->now();
  msg->header.frame_id = mapBag()->frame();
  msg->publisher_id = publisher_id_;
  msg->update_index = ++update_counter_;
  msg->entries = std::move( entries );
  const size_t entry_count = msg->entries.size();
  const int64_t update_index = msg->update_index;
  update_publisher_->publish( std::move( msg ) );
  MBR_LOG_DEBUG( "Published update with %zu entries, index %ld", entry_count, update_index );
}

bool MapBagPublisher::canPublishUpdateNow( std::chrono::steady_clock::time_point now ) const
{
  if ( update_publish_period_ <= std::chrono::steady_clock::duration::zero() ) {
    return true;
  }
  return now - last_update_publish_time_ >= update_publish_period_;
}

void MapBagPublisher::onMapUpdated( const map_bag::MapUpdateInformation &information ) noexcept
{
  if ( !hasRelevantUpdate( information, layers_ ) )
    return;

  using hector_math::GridMap;
  std::unique_lock lock( publish_mutex_ );

  const auto &map = information.map;
  MapBagUpdateEntry entry;
  entry.type = MapBagUpdateEntry::MAP_CHANGED;
  entry.row_offset = static_cast<int>( information.row_offset );
  entry.col_offset = static_cast<int>( information.column_offset );
  entry.new_rows = static_cast<int>( information.new_rows );
  entry.new_cols = static_cast<int>( information.new_cols );

  entry.map.header.frame_id = map->frame();
  entry.map.header.stamp = rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>( map->timestamp().time_since_epoch() )
          .count() );
  entry.map.id = map->id();
  entry.map.origin = hector_math::vectorToPointMsg( map->origin() );
  entry.map.resolution = map->resolution();
  entry.map.gradient_x = map->gradientX();
  entry.map.gradient_y = map->gradientY();
  entry.map.rows = static_cast<int>( information.new_rows );
  entry.map.cols = static_cast<int>( information.new_cols );

  for ( const auto &layer_update : information.layer_updates ) {
    const auto &layer_base = layer_update.layer;
    auto layer = std::dynamic_pointer_cast<const map_bag::MapLayer>( layer_base );
    if ( !layer )
      continue; // Skip non-float layers (e.g., DataLayer)
    if ( !layers_.empty() && layer->name() != "elevation" &&
         layers_.find( layer->name() ) == layers_.end() ) {
      continue;
    }
    const auto &block = layer_update.updated_block;
    entry.map.layers.push_back( message_conversions::mapLayerBlockToMsg(
        layer->name(), layer->resolution(),
        layer->data().block( block.x0, block.y0, block.rows, block.cols ), block.x0, block.y0 ) );
  }
  publishUpdate( std::move( entry ) );
  MBR_LOG_DEBUG( "Addedd map update for map %s", map->id().c_str() );
}

void MapBagPublisher::onMapCreated( const map_bag::MapCreateInformation &information ) noexcept
{
  std::unique_lock lock( publish_mutex_ );
  MapBagUpdateEntry entry;
  entry.type = MapBagUpdateEntry::MAP_CREATED;
  entry.map = message_conversions::mapToMapMsg( information.map, layers_ );
  publishUpdate( std::move( entry ) );
  MBR_LOG_DEBUG( "Added map creation for map %s", information.map->id().c_str() );
}

void MapBagPublisher::onMapDeleted( const map_bag::MapDeleteInformation &information ) noexcept
{
  std::unique_lock lock( publish_mutex_ );
  MapBagUpdateEntry entry;
  entry.type = MapBagUpdateEntry::MAP_DELETED;
  entry.map.id = information.map->id();
  publishUpdate( std::move( entry ) );
  MBR_LOG_DEBUG( "Added map deletion for map %s", information.map->id().c_str() );
}

void MapBagPublisher::onMapMerged( const map_bag::MapMergeInformation &information ) noexcept
{
  std::unique_lock lock( publish_mutex_ );

  // The target's grown geometry and merged layers arrive as a regular MAP_CHANGED (its normal
  // update fired just before this). This entry names target and source and carries the placement
  // and take-mask so the subscriber folds the source's layers (including any it maintains locally)
  // into the target identically, then drops it.
  const map_bag::Grid2D<bool> &mask = information.take_from_source;
  MapBagUpdateEntry entry;
  entry.type = MapBagUpdateEntry::MAP_MERGED;
  entry.map.id = information.target->id();
  entry.merge_source_id = information.source->id();
  entry.row_offset = static_cast<int32_t>( information.placement.row );
  entry.col_offset = static_cast<int32_t>( information.placement.col );
  entry.new_rows = static_cast<int32_t>( mask.rows() );
  entry.new_cols = static_cast<int32_t>( mask.cols() );
  // Bit-pack the take-mask row-major (bit i = row * cols + col, LSB first) to cut its wire size 8x.
  const Eigen::Index cell_count = mask.rows() * mask.cols();
  entry.merge_mask.assign( static_cast<size_t>( ( cell_count + 7 ) / 8 ), 0 );
  size_t bit_index = 0;
  for ( const auto &[row, col] : map_bag::Grid2DIndexIterator( mask ) ) {
    if ( mask( row, col ) ) {
      entry.merge_mask[static_cast<size_t>( bit_index / 8 )] |=
          static_cast<uint8_t>( 1u << ( bit_index % 8 ) );
    }
    ++bit_index;
  }
  publishUpdate( std::move( entry ) );
  MBR_LOG_DEBUG( "Added map merge for target %s absorbing source %s",
                 information.target->id().c_str(), information.source->id().c_str() );
}

void MapBagPublisher::onMapBagCleared() noexcept
{
  std::unique_lock lock( publish_mutex_ );
  MapBagUpdateEntry entry;
  entry.type = MapBagUpdateEntry::MAP_BAG_CLEARED;
  publishUpdate( std::move( entry ) );
  MBR_LOG_DEBUG( "Added map bag cleared" );
}
} // namespace map_bag_ros
