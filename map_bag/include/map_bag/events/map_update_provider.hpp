//
// Created by Stefan Fabian on 18.02.21.
//

#ifndef MAP_BAG_MAP_UPDATE_PROVIDER_HPP
#define MAP_BAG_MAP_UPDATE_PROVIDER_HPP

#include "map_bag/events/map_layer_update_provider.hpp"
#include "map_bag/events/subscription.hpp"
#include <hector_math/types.h>
#include <memory>
#include <mutex>
#include <vector>

namespace map_bag
{
class Map;

struct MapUpdateInformation {
  std::shared_ptr<Map> map;
  std::vector<MapLayerUpdateInformation> layer_updates;
  //! The old and new size of the map
  Eigen::Index old_rows;
  Eigen::Index new_rows;
  Eigen::Index old_cols;
  Eigen::Index new_cols;
  //! The offset of the old data in the map if resized
  Eigen::Index row_offset;
  Eigen::Index column_offset;
};

class MapUpdateProvider : public std::enable_shared_from_this<MapUpdateProvider>
{
public:
  using UpdateInformation = MapUpdateInformation;
  using UpdateCallback = std::function<void( const UpdateInformation & )>;

  MapUpdateProvider() = default;

  MapUpdateProvider( const MapUpdateProvider & ) = delete;
  MapUpdateProvider( MapUpdateProvider &&other ) = delete;
  MapUpdateProvider &operator=( const MapUpdateProvider & ) = delete;
  MapUpdateProvider &operator=( MapUpdateProvider &&other ) = delete;

  [[nodiscard]] Subscription::Ptr registerUpdateCallback( const UpdateCallback &callback ) const;

protected:
  void notifyUpdateListeners( const MapUpdateInformation &information );

private:
  void removeUpdateCallback( const Subscription *sub ) const;

  mutable std::vector<Subscription *> update_subscriptions_;
  mutable std::mutex update_mutex_;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_UPDATE_PROVIDER_HPP
