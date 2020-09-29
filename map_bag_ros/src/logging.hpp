//
// Created by stefan on 05.08.24.
//

#ifndef MAP_BAG_ROS_LOGGING_HPP
#define MAP_BAG_ROS_LOGGING_HPP

#include <rclcpp/logging.hpp>

#define MBR_LOG_DEBUG( ... ) RCLCPP_DEBUG( rclcpp::get_logger( "map_bag_ros" ), __VA_ARGS__ )
#define MBR_LOG_INFO( ... ) RCLCPP_INFO( rclcpp::get_logger( "map_bag_ros" ), __VA_ARGS__ )
#define MBR_LOG_WARN( ... ) RCLCPP_WARN( rclcpp::get_logger( "map_bag_ros" ), __VA_ARGS__ )
#define MBR_LOG_ERROR( ... ) RCLCPP_ERROR( rclcpp::get_logger( "map_bag_ros" ), __VA_ARGS__ )
#define MBR_LOG_FATAL( ... ) RCLCPP_FATAL( rclcpp::get_logger( "map_bag_ros" ), __VA_ARGS__ )

#endif // MAP_BAG_ROS_LOGGING_HPP
