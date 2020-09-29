//
// Created by stefan on 02.08.24.
//

#include "map_bag/events/map_layer_update_provider.hpp"
#include "./subscription_impl.hpp"

namespace map_bag
{

MapLayerUpdateProvider::MapLayerUpdateProvider( const MapLayerUpdateProvider &other )
    : std::enable_shared_from_this<MapLayerUpdateProvider>( other )
{ /* copies do not copy callbacks */
}

MapLayerUpdateProvider::MapLayerUpdateProvider( MapLayerUpdateProvider &&other ) noexcept
{
  std::unique_lock lock( other.update_mutex_ );
  update_subscriptions_ = std::move( other.update_subscriptions_ );
}

MapLayerUpdateProvider &MapLayerUpdateProvider::operator=( const MapLayerUpdateProvider & ) noexcept
{
  // copies do not copy callbacks
  return *this;
}

MapLayerUpdateProvider &MapLayerUpdateProvider::operator=( MapLayerUpdateProvider &&other ) noexcept
{
  std::unique_lock lock( other.update_mutex_ );
  update_subscriptions_ = std::move( other.update_subscriptions_ );
  return *this;
}

Subscription::Ptr MapLayerUpdateProvider::registerUpdateCallback(
    const MapLayerUpdateProvider::UpdateCallback &callback ) const
{
  std::lock_guard lock( update_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<UpdateCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeUpdateCallback( sub ); },
      callback );
  update_subscriptions_.push_back( result.get() );
  return result;
}

void MapLayerUpdateProvider::notifyUpdateListeners( const MapLayerUpdateInformation &information )
{
  std::lock_guard lock( update_mutex_ );
  for ( auto &sub : update_subscriptions_ ) {
    static_cast<SubscriptionImpl<UpdateCallback> *>( sub )->callback( information );
  }
}

void MapLayerUpdateProvider::removeUpdateCallback( const Subscription *sub ) const
{
  std::lock_guard lock( update_mutex_ );
  for ( auto it = update_subscriptions_.begin(); it != update_subscriptions_.end(); ++it ) {
    if ( *it != sub )
      continue;
    update_subscriptions_.erase( it );
    return;
  }
  assert( false && "removeUpdateCallback was called but the subscription wasn't found!" );
}
} // namespace map_bag
