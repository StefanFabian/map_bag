//
// Created by stefan on 02.08.24.
//

#ifndef MAP_BAG_MAP_BAG_UPDATE_PROVIDER_HPP
#define MAP_BAG_MAP_BAG_UPDATE_PROVIDER_HPP

#include "map_bag/events/subscription.hpp"
#include "map_bag/map.hpp"
#include "map_bag/math/grid_2d.hpp"
#include "map_bag/math/index.hpp"
#include <hector_math/types.h>
#include <memory>
#include <mutex>
#include <vector>

namespace map_bag
{

struct MapCreateInformation {
  std::shared_ptr<const Map> map;
};

struct MapDeleteInformation {
  std::shared_ptr<const Map> map;
};

//! A merge of one source map into a surviving target map: the source's writable layers were folded into
//! the target over the source's footprint at @ref placement, taking the source's value only where @ref
//! take_from_source is set, and the source removed from the bag. The target's own resize+data arrives
//! through its normal update notification; this event additionally lets dependents mirror the merge
//! (e.g. fold their own extra layers from the source) before the source is gone.
struct MapMergeInformation {
  std::shared_ptr<Map> target;
  std::shared_ptr<const Map> source;
  //! Location of the source's (0,0) cell within the resized target.
  MapIndex placement;
  //! Per source-cell decision, sized to the source footprint (source rows x source cols). True
  //! means the target took the source's value at that cell; false means the target kept its own.
  Grid2D<bool> take_from_source;
};

class MapBagUpdateProvider : public std::enable_shared_from_this<MapBagUpdateProvider>
{
public:
  using MapCreateCallback = std::function<void( const MapCreateInformation & )>;
  using MapDeleteCallback = std::function<void( const MapDeleteInformation & )>;
  using MapMergeCallback = std::function<void( const MapMergeInformation & )>;
  using MapClearCallback = std::function<void()>;
  using UpdateBeginCallback = std::function<void()>;
  using UpdateFinishedCallback = std::function<void()>;

  MapBagUpdateProvider();

  MapBagUpdateProvider( const MapBagUpdateProvider & );

  MapBagUpdateProvider( MapBagUpdateProvider &&other ) noexcept;

  MapBagUpdateProvider &operator=( const MapBagUpdateProvider & ) noexcept;

  MapBagUpdateProvider &operator=( MapBagUpdateProvider &&other ) noexcept;

  virtual ~MapBagUpdateProvider() = default;

  [[nodiscard]] Subscription::Ptr registerMapCreateCallback( const MapCreateCallback &callback ) const;

  [[nodiscard]] Subscription::Ptr registerMapDeleteCallback( const MapDeleteCallback &callback ) const;

  [[nodiscard]] Subscription::Ptr registerMapMergeCallback( const MapMergeCallback &callback ) const;

  [[nodiscard]] Subscription::Ptr registerClearCallback( const MapClearCallback &callback ) const;

  [[nodiscard]] Subscription::Ptr
  registerUpdateBeginCallback( const UpdateBeginCallback &callback ) const;

  [[nodiscard]] Subscription::Ptr
  registerUpdateFinishedCallback( const UpdateFinishedCallback &callback ) const;

protected:
  void notifyUpdateListeners( const MapCreateInformation &information );

  void notifyUpdateListeners( const MapDeleteInformation &information );

  void notifyUpdateListeners( const MapMergeInformation &information );

  void notifyClearListeners();

  void notifyUpdateBeginListeners();

  void notifyUpdateFinishedListeners();

private:
  void removeMapCreateCallback( const Subscription *sub ) const;
  void removeMapDeleteCallback( const Subscription *sub ) const;
  void removeMapMergeCallback( const Subscription *sub ) const;
  void removeClearCallback( const Subscription *sub ) const;
  void removeUpdateBeginCallback( const Subscription *sub ) const;
  void removeUpdateFinishedCallback( const Subscription *sub ) const;

  mutable std::vector<Subscription *> create_subscriptions_;
  mutable std::vector<Subscription *> delete_subscriptions_;
  mutable std::vector<Subscription *> merge_subscriptions_;
  mutable std::vector<Subscription *> clear_subscriptions_;
  mutable std::vector<Subscription *> update_begin_subscriptions_;
  mutable std::vector<Subscription *> update_finished_subscriptions_;
  mutable std::mutex create_mutex_;
  mutable std::mutex delete_mutex_;
  mutable std::mutex merge_mutex_;
  mutable std::mutex clear_mutex_;
  mutable std::mutex update_begin_mutex_;
  mutable std::mutex update_finished_mutex_;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_BAG_UPDATE_PROVIDER_HPP
