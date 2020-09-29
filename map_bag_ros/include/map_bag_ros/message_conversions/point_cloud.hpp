//
// Created by stefan on 31.01.25.
//

#ifndef MAP_BAG_ROS_POINT_CLOUD_HPP
#define MAP_BAG_ROS_POINT_CLOUD_HPP

#include <map_bag/integrators/point_cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace map_bag_ros::message_conversions
{

//! Converts a sensor_msgs::msg::PointCloud2 message to a map_bag::PointCloud.
map_bag::PointCloud msgToPointCloud( const sensor_msgs::msg::PointCloud2 &msg );

//! Converts a map_bag::PointCloud to a sensor_msgs::msg::PointCloud2 message.
//! If include_normals is true and the PointCloud contains normals, they will be included in the message.
sensor_msgs::msg::PointCloud2 pointCloudToMsg( const map_bag::PointCloud &cloud,
                                               bool include_normals = true );

} // namespace map_bag_ros::message_conversions
#endif // MAP_BAG_ROS_POINT_CLOUD_HPP
