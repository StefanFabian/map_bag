//
// Created by stefan on 13.08.24.
//

#include "map_bag/events/map_bag_listener.hpp"

namespace map_bag
{

MapBagListener::MapBagListener( MapBag::ConstSharedPtr map_bag ) : map_bag_( std::move( map_bag ) )
{
  setupSubscriptions();
}

MapBagListener::MapBagListener( const MapBagListener &other ) : map_bag_( other.map_bag_ )
{
  setupSubscriptions();
}

MapBagListener::MapBagListener( MapBagListener &&other ) noexcept
{
  if ( !other.map_bag_ )
    return;
  // Lock to ensure there are no updates during move.
  auto lock = other.map_bag_->lockForRead();
  map_bag_ = std::move( other.map_bag_ );
  other.unsubscribe();
  setupSubscriptions();
}

MapBagListener &MapBagListener::operator=( const MapBagListener &other ) noexcept
{
  map_bag_ = other.map_bag_;
  setupSubscriptions();
  return *this;
}

MapBagListener &MapBagListener::operator=( MapBagListener &&other ) noexcept
{
  if ( !other.map_bag_ )
    return *this;
  // Lock to ensure there are no updates during move.
  auto lock = other.map_bag_->lockForRead();
  other.unsubscribe();
  map_bag_ = std::move( other.map_bag_ );
  setupSubscriptions();
  return *this;
}

void MapBagListener::subscribe( MapBag::ConstSharedPtr map_bag )
{
  map_bag_ = std::move( map_bag );
  setupSubscriptions();
}

void MapBagListener::unsubscribe()
{
  clear_subscription_.reset();
  create_subscription_.reset();
  delete_subscription_.reset();
  merge_subscription_.reset();
  update_begin_subscription_.reset();
  update_finished_subscription_.reset();
  update_subscriptions.clear();
}

void MapBagListener::setupSubscriptions()
{
  if ( map_bag_ == nullptr )
    return;
  auto lock = map_bag_->lockForRead();
  create_subscription_ = map_bag_->registerMapCreateCallback(
      [this]( auto &&info ) { mapCreated( std::forward<decltype( info )>( info ) ); } );
  delete_subscription_ = map_bag_->registerMapDeleteCallback(
      [this]( auto &&info ) { mapDeleted( std::forward<decltype( info )>( info ) ); } );
  merge_subscription_ = map_bag_->registerMapMergeCallback(
      [this]( auto &&info ) { merged( std::forward<decltype( info )>( info ) ); } );
  update_subscriptions.clear();
  for ( const auto &[_, map] : *map_bag_ ) {
    update_subscriptions.try_emplace(
        map->id(),
        map->registerUpdateCallback( [this]( const MapUpdateInformation &update_information ) {
          onMapUpdated( update_information );
        } ) );
  }
  clear_subscription_ = map_bag_->registerClearCallback( [this]() { cleared(); } );
  update_begin_subscription_ = map_bag_->registerUpdateBeginCallback( [this]() { onUpdateBegin(); } );
  update_finished_subscription_ =
      map_bag_->registerUpdateFinishedCallback( [this]() { onUpdateFinished(); } );
}

void MapBagListener::mapCreated( const MapCreateInformation &information )
{
  auto lock = map_bag_->lockForRead();
  update_subscriptions.try_emplace( information.map->id(),
                                    information.map->registerUpdateCallback(
                                        [this]( const MapUpdateInformation &update_information ) {
                                          onMapUpdated( update_information );
                                        } ) );
  onMapCreated( information );
}

void MapBagListener::mapDeleted( const MapDeleteInformation &information )
{
  update_subscriptions.erase( information.map->id() );
  onMapDeleted( information );
}

void MapBagListener::merged( const MapMergeInformation &information )
{
  // The source map was removed; drop its update subscription. The target survives and keeps its
  // subscription.
  update_subscriptions.erase( information.source->id() );
  onMapMerged( information );
}

void MapBagListener::cleared()
{
  update_subscriptions.clear();
  onMapBagCleared();
}
} // namespace map_bag
