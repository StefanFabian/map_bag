//
// Created by stefan on 18.01.24.
//

#ifndef MAP_BAG_ROS_TF2_INTEGRATOR_BASE_HPP
#define MAP_BAG_ROS_TF2_INTEGRATOR_BASE_HPP

#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace map_bag_ros
{
namespace integrators
{
class Tf2IntegratorBase
{
public:
  //! Template node type so pointer or smart pointer can be used.
  template<typename NodeT>
  Tf2IntegratorBase( NodeT &&node, rclcpp::Duration tf_timeout )
      : tf_buffer_( node->get_clock() ), tf_listener_( tf_buffer_, node ),
        tf_timeout_( tf_timeout ), logger_( node->get_logger() ), clock_( node->get_clock() )
  {
  }

  virtual ~Tf2IntegratorBase() = default;

  bool canTransform( const std::string &target_frame, const std::string &source_frame,
                     const rclcpp::Time &time ) const
  {
    return tf_buffer_.canTransform( target_frame, source_frame, time, tf_timeout_ );
  }

  bool getTransform( const std::string &target_frame, const std::string &source_frame,
                     const rclcpp::Time &time, Eigen::Isometry3d &transform )
  {
    try {
      geometry_msgs::msg::TransformStamped transform_msg =
          tf_buffer_.lookupTransform( target_frame, source_frame, time, tf_timeout_ );
      transform = tf2::transformToEigen( transform_msg );
      return true;
    } catch ( tf2::ExtrapolationException &ex ) {
      RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 10000,
          "Extrapolation error while trying to look up transform from '%s' to '%s'. Can't "
          "merge heightmap.\nError: %s",
          source_frame.c_str(), target_frame.c_str(), ex.what() );
    } catch ( tf2::LookupException &ex ) {
      RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 10000,
          "Failed to look up transform from '%s' to '%s'. Can't merge heightmap.\nError: %s",
          source_frame.c_str(), target_frame.c_str(), ex.what() );
    } catch ( tf2::ConnectivityException &ex ) {
      RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 10000,
          "Connectivity exception when trying to look up transform from '%s' to '%s'. Can't "
          "merge heightmap.\nError: %s",
          source_frame.c_str(), target_frame.c_str(), ex.what() );
    } catch ( tf2::InvalidArgumentException &ex ) {
      RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 10000,
          "Invalid argument exception while trying to look up transform from '%s' to '%s'. "
          "Can't merge heightmap.\nError: %s",
          source_frame.c_str(), target_frame.c_str(), ex.what() );
    }
    return false;
  }

  // Private helper method for use with bag processing.
  void _setTransform( const tf2_msgs::msg::TFMessage &msg, const std::string &authority,
                      bool is_static )
  {
    for ( const auto &t : msg.transforms ) { tf_buffer_.setTransform( t, authority, is_static ); }
  }

  // Private helper method for use with bag processing.
  void _setTransform( const geometry_msgs::msg::TransformStamped &transform_msg,
                      const std::string &authority, bool is_static )
  {
    tf_buffer_.setTransform( transform_msg, authority, is_static );
  }

protected:
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Duration tf_timeout_;

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
};
} // namespace integrators
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_TF2_INTEGRATOR_BASE_HPP
