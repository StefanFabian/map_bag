//
// Created by stefan on 24.04.24.
//

#ifndef MAP_BAG_MAP_BAG_LISTENER_HPP
#define MAP_BAG_MAP_BAG_LISTENER_HPP

#include "map_bag/map_bag.hpp"

namespace map_bag
{

/*!
 * Listens to changes in the wrapped MapBag and provides callback methods to update on change.
 * Handles change subscription and provides methods to update the processed layers on changes of the input layers.
 */
class MapBagListener
{
public:
  MAP_BAG_PTR_DEFINITIONS( MapBagListener );

  explicit MapBagListener( MapBag::ConstSharedPtr map_bag );

  MapBagListener( const MapBagListener &other );

  MapBagListener( MapBagListener &&other ) noexcept;

  virtual ~MapBagListener() = default;

  MapBagListener &operator=( const MapBagListener &other ) noexcept;

  MapBagListener &operator=( MapBagListener &&other ) noexcept;

  const MapBag::ConstSharedPtr &mapBag() const { return map_bag_; }

protected:
  //! Can be used to change the subscribed MapBag.
  //! Useful if the MapBag is not known at construction time or can be changed.
  void subscribe( MapBag::ConstSharedPtr map_bag );

  // Unsubscribes from the current MapBag. After this call, no callbacks will be called anymore.
  void unsubscribe();

  //! Called when a map is updated. Must not throw.
  virtual void onMapUpdated( const MapUpdateInformation &information ) noexcept
  {
    (void)information;
  }

  //! Called when a map is created. Must not throw.
  virtual void onMapCreated( const MapCreateInformation &information ) noexcept = 0;

  //! Called when a map is deleted. Must not throw.
  virtual void onMapDeleted( const MapDeleteInformation &information ) noexcept = 0;

  //! Called when a source map was merged into a surviving target map. Must not throw.
  //! The target's change is delivered separately through its normal update notification, so the
  //! default only conveys the source's removal, keeping merge-unaware listeners correct.
  virtual void onMapMerged( const MapMergeInformation &information ) noexcept
  {
    onMapDeleted( MapDeleteInformation{ information.source } );
  }

  //! Called when the MapBag is cleared (all maps are removed). Must not throw.
  virtual void onMapBagCleared() noexcept = 0;

  //! Called before a group of updates from a single MapBagWriter scope. Must not throw.
  virtual void onUpdateBegin() noexcept { }

  //! Called after all updates from a single MapBagWriter scope have been dispatched. Must not throw.
  virtual void onUpdateFinished() noexcept { }

private:
  void setupSubscriptions();

  void mapCreated( const MapCreateInformation &information );

  void mapDeleted( const MapDeleteInformation &information );

  void merged( const MapMergeInformation &information );

  void cleared();

  std::unordered_map<map_id_t, Subscription::Ptr> update_subscriptions;
  Subscription::Ptr create_subscription_;
  Subscription::Ptr delete_subscription_;
  Subscription::Ptr merge_subscription_;
  Subscription::Ptr clear_subscription_;
  Subscription::Ptr update_begin_subscription_;
  Subscription::Ptr update_finished_subscription_;
  MapBag::ConstSharedPtr map_bag_;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_BAG_LISTENER_HPP
