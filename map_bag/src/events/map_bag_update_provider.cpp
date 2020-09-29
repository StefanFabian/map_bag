//
// Created by stefan on 07.09.24.
//

#include "map_bag/events/map_bag_update_provider.hpp"
#include "./subscription_impl.hpp"

namespace map_bag
{
MapBagUpdateProvider::MapBagUpdateProvider() = default;

MapBagUpdateProvider::MapBagUpdateProvider( const MapBagUpdateProvider &other )
    : std::enable_shared_from_this<MapBagUpdateProvider>( other )
{ /* copies do not copy callbacks */
}

MapBagUpdateProvider::MapBagUpdateProvider( MapBagUpdateProvider &&other ) noexcept
{
  std::scoped_lock lock( other.create_mutex_, other.delete_mutex_, other.merge_mutex_,
                         other.clear_mutex_, other.update_begin_mutex_,
                         other.update_finished_mutex_ );
  create_subscriptions_ = std::move( other.create_subscriptions_ );
  delete_subscriptions_ = std::move( other.delete_subscriptions_ );
  merge_subscriptions_ = std::move( other.merge_subscriptions_ );
  clear_subscriptions_ = std::move( other.clear_subscriptions_ );
  update_begin_subscriptions_ = std::move( other.update_begin_subscriptions_ );
  update_finished_subscriptions_ = std::move( other.update_finished_subscriptions_ );
}

MapBagUpdateProvider &MapBagUpdateProvider::operator=( const MapBagUpdateProvider & ) noexcept
{
  // copies do not copy callbacks
  return *this;
}

MapBagUpdateProvider &MapBagUpdateProvider::operator=( MapBagUpdateProvider &&other ) noexcept
{
  std::scoped_lock lock( other.create_mutex_, other.delete_mutex_, other.merge_mutex_,
                         other.clear_mutex_, other.update_begin_mutex_,
                         other.update_finished_mutex_ );
  create_subscriptions_ = std::move( other.create_subscriptions_ );
  delete_subscriptions_ = std::move( other.delete_subscriptions_ );
  merge_subscriptions_ = std::move( other.merge_subscriptions_ );
  clear_subscriptions_ = std::move( other.clear_subscriptions_ );
  update_begin_subscriptions_ = std::move( other.update_begin_subscriptions_ );
  update_finished_subscriptions_ = std::move( other.update_finished_subscriptions_ );
  return *this;
}

Subscription::Ptr MapBagUpdateProvider::registerMapCreateCallback(
    const MapBagUpdateProvider::MapCreateCallback &callback ) const
{
  std::lock_guard lock( create_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<MapCreateCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeMapCreateCallback( sub ); },
      callback );
  create_subscriptions_.push_back( result.get() );
  return result;
}

Subscription::Ptr MapBagUpdateProvider::registerMapDeleteCallback(
    const MapBagUpdateProvider::MapDeleteCallback &callback ) const
{
  std::lock_guard lock( delete_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<MapDeleteCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeMapDeleteCallback( sub ); },
      callback );
  delete_subscriptions_.push_back( result.get() );
  return result;
}

Subscription::Ptr MapBagUpdateProvider::registerMapMergeCallback(
    const MapBagUpdateProvider::MapMergeCallback &callback ) const
{
  std::lock_guard lock( merge_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<MapMergeCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeMapMergeCallback( sub ); },
      callback );
  merge_subscriptions_.push_back( result.get() );
  return result;
}

Subscription::Ptr MapBagUpdateProvider::registerClearCallback( const MapClearCallback &callback ) const
{
  std::lock_guard lock( clear_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<MapClearCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeClearCallback( sub ); },
      callback );
  clear_subscriptions_.push_back( result.get() );
  return result;
}

void MapBagUpdateProvider::notifyUpdateListeners( const MapCreateInformation &information )
{
  std::lock_guard lock( create_mutex_ );
  for ( auto &sub : create_subscriptions_ ) {
    static_cast<SubscriptionImpl<MapCreateCallback> *>( sub )->callback( information );
  }
}

void MapBagUpdateProvider::notifyUpdateListeners( const MapDeleteInformation &information )
{
  std::lock_guard lock( delete_mutex_ );
  for ( auto &sub : delete_subscriptions_ ) {
    static_cast<SubscriptionImpl<MapDeleteCallback> *>( sub )->callback( information );
  }
}

void MapBagUpdateProvider::notifyUpdateListeners( const MapMergeInformation &information )
{
  std::lock_guard lock( merge_mutex_ );
  for ( auto &sub : merge_subscriptions_ ) {
    static_cast<SubscriptionImpl<MapMergeCallback> *>( sub )->callback( information );
  }
}

void MapBagUpdateProvider::notifyClearListeners()
{
  std::lock_guard lock( clear_mutex_ );
  for ( auto &sub : clear_subscriptions_ ) {
    static_cast<SubscriptionImpl<MapClearCallback> *>( sub )->callback();
  }
}

void MapBagUpdateProvider::removeMapCreateCallback( const Subscription *sub ) const
{
  std::lock_guard lock( create_mutex_ );
  for ( auto it = create_subscriptions_.begin(); it != create_subscriptions_.end(); ++it ) {
    if ( *it != sub )
      continue;
    create_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeMapCreateCallback was called but the subscription wasn't found!" );
}

void MapBagUpdateProvider::removeMapDeleteCallback( const Subscription *sub ) const
{
  std::lock_guard lock( delete_mutex_ );
  for ( auto it = delete_subscriptions_.begin(); it != delete_subscriptions_.end(); ++it ) {
    if ( *it != sub )
      continue;
    delete_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeMapCreateCallback was called but the subscription wasn't found!" );
}

void MapBagUpdateProvider::removeMapMergeCallback( const Subscription *sub ) const
{
  std::lock_guard lock( merge_mutex_ );
  for ( auto it = merge_subscriptions_.begin(); it != merge_subscriptions_.end(); ++it ) {
    if ( *it != sub )
      continue;
    merge_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeMapMergeCallback was called but the subscription wasn't found!" );
}

void MapBagUpdateProvider::removeClearCallback( const Subscription *sub ) const
{
  std::lock_guard lock( clear_mutex_ );
  for ( auto it = clear_subscriptions_.begin(); it != clear_subscriptions_.end(); ++it ) {
    if ( *it != sub )
      continue;
    clear_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeClearCallback was called but the subscription wasn't found!" );
}

Subscription::Ptr
MapBagUpdateProvider::registerUpdateBeginCallback( const UpdateBeginCallback &callback ) const
{
  std::lock_guard lock( update_begin_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<UpdateBeginCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeUpdateBeginCallback( sub ); },
      callback );
  update_begin_subscriptions_.push_back( result.get() );
  return result;
}

Subscription::Ptr
MapBagUpdateProvider::registerUpdateFinishedCallback( const UpdateFinishedCallback &callback ) const
{
  std::lock_guard lock( update_finished_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<UpdateFinishedCallback>>(
      shared_from_this(),
      [this]( const Subscription *sub ) { removeUpdateFinishedCallback( sub ); }, callback );
  update_finished_subscriptions_.push_back( result.get() );
  return result;
}

void MapBagUpdateProvider::notifyUpdateBeginListeners()
{
  std::lock_guard lock( update_begin_mutex_ );
  for ( auto &sub : update_begin_subscriptions_ ) {
    static_cast<SubscriptionImpl<UpdateBeginCallback> *>( sub )->callback();
  }
}

void MapBagUpdateProvider::notifyUpdateFinishedListeners()
{
  std::lock_guard lock( update_finished_mutex_ );
  for ( auto &sub : update_finished_subscriptions_ ) {
    static_cast<SubscriptionImpl<UpdateFinishedCallback> *>( sub )->callback();
  }
}

void MapBagUpdateProvider::removeUpdateBeginCallback( const Subscription *sub ) const
{
  std::lock_guard lock( update_begin_mutex_ );
  for ( auto it = update_begin_subscriptions_.begin(); it != update_begin_subscriptions_.end();
        ++it ) {
    if ( *it != sub )
      continue;
    update_begin_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeUpdateBeginCallback was called but the subscription wasn't found!" );
}

void MapBagUpdateProvider::removeUpdateFinishedCallback( const Subscription *sub ) const
{
  std::lock_guard lock( update_finished_mutex_ );
  for ( auto it = update_finished_subscriptions_.begin();
        it != update_finished_subscriptions_.end(); ++it ) {
    if ( *it != sub )
      continue;
    update_finished_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeUpdateFinishedCallback was called but the subscription wasn't found!" );
}

} // namespace map_bag
