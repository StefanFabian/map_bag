//
// Created by stefan on 02.08.24.
//

#include "map_bag/events/map_update_provider.hpp"
#include "./subscription_impl.hpp"

namespace map_bag
{

Subscription::Ptr
MapUpdateProvider::registerUpdateCallback( const MapUpdateProvider::UpdateCallback &callback ) const
{
  std::lock_guard lock( update_mutex_ );
  auto result = std::make_unique<SubscriptionImpl<UpdateCallback>>(
      shared_from_this(), [this]( const Subscription *sub ) { removeUpdateCallback( sub ); },
      callback );
  update_subscriptions_.push_back( result.get() );
  return result;
}

void MapUpdateProvider::notifyUpdateListeners( const MapUpdateInformation &information )
{
  std::lock_guard lock( update_mutex_ );
  for ( auto &sub : update_subscriptions_ ) {
    static_cast<SubscriptionImpl<UpdateCallback> *>( sub )->callback( information );
  }
}

void MapUpdateProvider::removeUpdateCallback( const Subscription *sub ) const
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
