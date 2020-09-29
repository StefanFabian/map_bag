//
// Created by Stefan Fabian on 13.06.26.
//

#ifndef MAP_BAG_ROS_MAP_BAG_UPDATE_AGGREGATOR_H
#define MAP_BAG_ROS_MAP_BAG_UPDATE_AGGREGATOR_H

#include <map_bag/map_bag.hpp>
#include <map_bag_msgs/msg/map_bag_update_entry.hpp>
#include <map_bag_ros/message_conversions/map.hpp>
#include <set>
#include <string>
#include <vector>

namespace map_bag_ros
{

/*!
 * Coalesces a stream of map bag update entries into the smallest buffer that still reproduces the
 * same final state on a subscriber. Queued entries are merged in place: consecutive changes to a
 * map collapse into one, a delete cancels a pending create, a clear drops everything before it, and
 * grow-only resizes compose. The buffer can then be taken for publishing.
 *
 * Layer data is buffered uncompressed; compression is a transport concern handled by the publisher
 * when the taken buffer is sent.
 *
 * The aggregator is not internally synchronized; the caller must serialize access (the publisher
 * holds its publish mutex around every call).
 */
class MapBagUpdateAggregator
{
public:
  MapBagUpdateAggregator( map_bag::MapBag::ConstSharedPtr map, std::set<std::string> layers );

  //! Coalesce an entry into the pending buffer.
  void queue( map_bag_msgs::msg::MapBagUpdateEntry entry );

  bool empty() const { return pending_.empty(); }

  //! Refresh any snapshots that went stale while buffered, then move out and clear the buffer.
  std::vector<map_bag_msgs::msg::MapBagUpdateEntry> takePending();

private:
  void queueMapChanged( map_bag_msgs::msg::MapBagUpdateEntry entry );
  bool refreshMapCreatedEntry( map_bag_msgs::msg::MapBagUpdateEntry &entry ) const;
  bool mergeMapChangedLayers( map_bag_msgs::msg::MapBagUpdateEntry &pending,
                              const map_bag_msgs::msg::MapBagUpdateEntry &entry ) const;

  map_bag::MapBag::ConstSharedPtr map_bag_;
  std::set<std::string> layers_;
  std::vector<map_bag_msgs::msg::MapBagUpdateEntry> pending_;
  //! Maps whose pending MAP_CREATED snapshot is outdated and needs a refresh before publishing.
  std::set<std::string> stale_creates_;
};
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_MAP_BAG_UPDATE_AGGREGATOR_H
