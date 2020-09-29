//
// Created by Stefan Fabian on 18.10.23.
//

#ifndef MAP_BAG_ROS_MAPPER_HPP
#define MAP_BAG_ROS_MAPPER_HPP

#include "map_bag_ros/integrators/sensor.hpp"
#include "map_bag_ros/integrators/tf2_wavefront_integrator.hpp"
#include "map_bag_ros/map_bag_publisher.hpp"
#include <map_bag_msgs/srv/save_map_bag.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace map_bag_ros
{

class Mapper
{
public:
  Mapper( rclcpp::Node::SharedPtr node, std::vector<map_bag_ros::integrators::Sensor> sensors,
          double resolution, const std::string &map_frame,
          const map_bag::integrators::wavefront::WavefrontIntegratorSettings &settings = {} );

  map_bag::MapBag::ConstSharedPtr mapBag() const { return map_; }

  rclcpp::Node::SharedPtr node() { return node_; }

private:
  void onPointcloudMessage( const map_bag_ros::integrators::Sensor &sensor,
                            const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud );

  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> pointcloud_subs_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr occupany_cloud_pub_;
  rclcpp::Service<map_bag_msgs::srv::SaveMapBag>::SharedPtr save_map_bag_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  map_bag::MapBag::SharedPtr map_;
  MapBagPublisher::SharedPtr map_bag_publisher_;
  integrators::Tf2WavefrontIntegrator::SharedPtr integrator_;
  std::vector<map_bag_ros::integrators::Sensor> sensors_;
  int counter_ = 0;
};
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_MAPPER_HPP
