//
// Created by Stefan Fabian on 19.03.21.
//

#ifndef MAP_BAG_ROS_MAP_BAG_PUBLISHER_H
#define MAP_BAG_ROS_MAP_BAG_PUBLISHER_H

#include <chrono>
#include <map_bag/events/map_bag_listener.hpp>
#include <map_bag_msgs/msg/map_bag.hpp>
#include <map_bag_msgs/msg/map_bag_update.hpp>
#include <map_bag_msgs/msg/map_bag_update_entry.hpp>
#include <map_bag_msgs/srv/get_map_bag.hpp>
#include <map_bag_ros/map_bag_update_aggregator.hpp>
#include <map_bag_ros/message_conversions/map.hpp>
#include <optional>
#include <rclcpp/node.hpp>
#include <rclcpp/timer.hpp>
#include <set>

namespace map_bag_ros
{

class MapBagPublisher : public map_bag::MapBagListener
{
public:
  using SharedPtr = std::shared_ptr<MapBagPublisher>;
  using ConstSharedPtr = std::shared_ptr<const MapBagPublisher>;

  static constexpr double DEFAULT_MAX_UPDATE_RATE = 2.0;

  /**
   *  @brief Creates the map bag service, update publisher and throttle timer on the given node.
   *  @param node The node the entities are created on. Accepts any node exposing the rclcpp node
   *              interface accessors, e.g. rclcpp::Node or rclcpp_lifecycle::LifecycleNode. The
   *              update publisher is always a plain publisher; a LifecycleNode's active state does
   *              not gate it. Thin forwarder that extracts the node interfaces and delegates.
   */
  template<typename NodeT>
  MapBagPublisher( NodeT &node, const std::string &ns, const map_bag::MapBag::ConstSharedPtr &map,
                   const std::set<std::string> &layers = { "elevation" },
                   const message_conversions::CompressionSettings &compression = {},
                   double max_update_rate = DEFAULT_MAX_UPDATE_RATE )
      : MapBagPublisher( node.get_node_base_interface(), node.get_node_services_interface(),
                         node.get_node_timers_interface(), node.get_node_parameters_interface(),
                         node.get_node_topics_interface(), node.get_clock(), node.get_logger(), ns,
                         map, layers, compression, max_update_rate )
  {
  }

  //! Creates the map bag service, update publisher and throttle timer from the given node
  //! interfaces. The templated constructor extracts these from a node and delegates here.
  MapBagPublisher( rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base,
                   rclcpp::node_interfaces::NodeServicesInterface::SharedPtr node_services,
                   rclcpp::node_interfaces::NodeTimersInterface::SharedPtr node_timers,
                   rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters,
                   rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr node_topics,
                   rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger, const std::string &ns,
                   const map_bag::MapBag::ConstSharedPtr &map, const std::set<std::string> &layers,
                   const message_conversions::CompressionSettings &compression,
                   double max_update_rate );

  ~MapBagPublisher() override;

  const std::string &ns() const;

  //! Number of subscribers on the update topic.
  size_t get_subscription_count() const;

protected:
  bool onMapBagRequest( const map_bag_msgs::srv::GetMapBag::Request::SharedPtr &,
                        const map_bag_msgs::srv::GetMapBag::Response::SharedPtr &resp );

  void onMapUpdated( const map_bag::MapUpdateInformation &information ) noexcept override;

  void onMapCreated( const map_bag::MapCreateInformation &information ) noexcept override;

  void onMapDeleted( const map_bag::MapDeleteInformation &information ) noexcept override;
  void onMapMerged( const map_bag::MapMergeInformation &information ) noexcept override;
  void onMapBagCleared() noexcept override;

  void onUpdateBegin() noexcept override;
  void onUpdateFinished() noexcept override;

private:
  void publishUpdate( map_bag_msgs::msg::MapBagUpdateEntry entry );
  void publishUpdates( std::vector<map_bag_msgs::msg::MapBagUpdateEntry> entries );
  void publishPendingUpdate( std::chrono::steady_clock::time_point now );
  void flushPendingUpdate( std::chrono::steady_clock::time_point now );
  void publishUpdateMessage( std::vector<map_bag_msgs::msg::MapBagUpdateEntry> entries );
  bool canPublishUpdateNow( std::chrono::steady_clock::time_point now ) const;

  std::set<std::string> layers_;
  message_conversions::CompressionSettings compression_settings_;
  MapBagUpdateAggregator aggregator_;
  rclcpp::Service<map_bag_msgs::srv::GetMapBag>::SharedPtr map_bag_service_;
  rclcpp::Publisher<map_bag_msgs::msg::MapBagUpdate>::SharedPtr update_publisher_;
  rclcpp::TimerBase::SharedPtr update_publish_timer_;
  rclcpp::Clock::SharedPtr clock_;
  std::mutex publish_mutex_;
  std::string ns_;
  std::array<uint64_t, 4> publisher_id_;
  int64_t update_counter_ = 0;
  bool updating_ = false;
  bool shutting_down_ = false;
  std::chrono::steady_clock::time_point last_update_publish_time_{};
  std::chrono::steady_clock::duration update_publish_period_{};
  std::vector<map_bag_msgs::msg::MapBagUpdateEntry> update_buffer_;
};
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_MAP_BAG_PUBLISHER_H
