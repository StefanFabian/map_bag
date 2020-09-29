//
// Created by stefan on 02.08.24.
//

#ifndef MAP_BAG_MAP_LAYER_UPDATE_PROVIDER_HPP
#define MAP_BAG_MAP_LAYER_UPDATE_PROVIDER_HPP

#include "map_bag/events/subscription.hpp"
#include <hector_math/types.h>
#include <mutex>

namespace map_bag
{
class LayerBase;

struct MapLayerUpdateInformation {
  std::shared_ptr<LayerBase> layer;
  hector_math::BlockIndices updated_block;
};

class MapLayerUpdateProvider : public std::enable_shared_from_this<MapLayerUpdateProvider>
{
public:
  using UpdateInformation = MapLayerUpdateInformation;
  using UpdateCallback = std::function<void( const UpdateInformation & )>;

  MapLayerUpdateProvider() = default;

  //! Callbacks are not copied in the copy constructor!
  MapLayerUpdateProvider( const MapLayerUpdateProvider & );

  MapLayerUpdateProvider( MapLayerUpdateProvider &&other ) noexcept;

  virtual ~MapLayerUpdateProvider() = default;

  MapLayerUpdateProvider &operator=( const MapLayerUpdateProvider & ) noexcept;

  MapLayerUpdateProvider &operator=( MapLayerUpdateProvider &&other ) noexcept;

  [[nodiscard]] Subscription::Ptr registerUpdateCallback( const UpdateCallback &callback ) const;

protected:
  void notifyUpdateListeners( const UpdateInformation &information );

private:
  void removeUpdateCallback( const Subscription *sub ) const;

  mutable std::vector<Subscription *> update_subscriptions_;
  mutable std::mutex update_mutex_;
};

} // namespace map_bag
#endif // MAP_LAYER_UPDATE_PROVIDER_HPP
