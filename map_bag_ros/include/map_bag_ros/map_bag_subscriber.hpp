//
// Created by Stefan Fabian on 19.03.21.
//

#ifndef MAP_BAG_ROS_MAP_BAG_SUBSCRIBER_H
#define MAP_BAG_ROS_MAP_BAG_SUBSCRIBER_H

#include <map_bag/map_bag.hpp>
#include <map_bag_msgs/msg/map_bag_update.hpp>
#include <map_bag_msgs/msg/map_bag_update_entry.hpp>
#include <map_bag_msgs/srv/get_map_bag.hpp>
#include <mutex>
#include <rclcpp/node.hpp>

namespace map_bag_ros
{

//! Subscribes to a map_bag namespace (service + update topic) and syncs the map bag
//! The subscriber is the sole authority on the map bag.
//! Additional layers can be added and modified but no changes may be made to the subscribed base
//! data to ensure the integrity of the map data is preserved.
class MapBagSubscriber
{
  using ReloadFuture = rclcpp::Client<map_bag_msgs::srv::GetMapBag>::SharedFutureAndRequestId;

public:
  using SharedPtr = std::shared_ptr<MapBagSubscriber>;
  using ConstSharedPtr = std::shared_ptr<const MapBagSubscriber>;

  enum Status { LOADING, OK, RELOADING };

  /**
   *  @brief Subscribes to a map bag service and returns a future that will be set once the map bag is loaded.
   *  @param node The node used to create the service client and subscription. Accepts any node
   *              exposing the rclcpp node interface accessors, e.g. rclcpp::Node or
   *              rclcpp_lifecycle::LifecycleNode. Thin forwarder that extracts the node interfaces
   *              and delegates.
   *  @param ns The namespace of the map bag publisher.
   *  @throws std::runtime_error if the service is not available or the timeout is reached without reply.
   */
  template<typename NodeT>
  MapBagSubscriber( NodeT &node, const std::string &ns )
      : MapBagSubscriber( node.get_node_base_interface(), node.get_node_graph_interface(),
                          node.get_node_services_interface(), node.get_node_parameters_interface(),
                          node.get_node_topics_interface(), ns )
  {
  }

  //! Creates the service client and update subscription from the given node interfaces and starts
  //! the loader thread. The templated constructor extracts these from a node and delegates here.
  MapBagSubscriber( rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base,
                    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph,
                    rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_services,
                    rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters,
                    rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics,
                    const std::string &ns );
  MapBagSubscriber( const MapBagSubscriber & ) = delete;

  virtual ~MapBagSubscriber();

  const std::string &ns() const;

  map_bag::MapBag::ConstSharedPtr map() const { return map_bag_; }

  map_bag::MapBag::SharedPtr map() { return map_bag_; }

  //! Wait for map to be (re)loaded.
  bool wait( const std::chrono::milliseconds &timeout = std::chrono::milliseconds( -1 ) ) const;

  Status status() const;

private:
  void reloadMap();

  void onMapBagUpdate( const map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr &update );

  void processMapBagUpdate( const map_bag_msgs::msg::MapBagUpdate &update );

  void applyEntry( const map_bag_msgs::msg::MapBagUpdateEntry &entry, map_bag::MapBagWriter &writer );

  void processMapBag( const map_bag_msgs::srv::GetMapBag::Response::ConstSharedPtr &response );

  const std::string ns_;
  mutable std::mutex update_mutex;
  std::atomic<bool> is_destructing_ = false;
  mutable std::condition_variable reload_condition_;
  std::thread init_thread_;
  map_bag::MapBag::SharedPtr map_bag_;
  rclcpp::Client<map_bag_msgs::srv::GetMapBag>::SharedPtr get_map_bag_client_;
  rclcpp::Subscription<map_bag_msgs::msg::MapBagUpdate>::SharedPtr map_bag_update_sub_;
  std::vector<map_bag_msgs::msg::MapBagUpdate::ConstSharedPtr> update_queue_;
  std::unique_ptr<ReloadFuture> reload_future_;
  std::array<uint64_t, 4> publisher_id_;
  int64_t update_counter_ = 0;
  bool is_reloading_;
};
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_MAP_BAG_SUBSCRIBER_H
