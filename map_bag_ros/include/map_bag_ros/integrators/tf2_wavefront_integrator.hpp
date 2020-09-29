//
// Created by Stefan Fabian on 20.10.23.
//

#ifndef MAP_BAG_ROS_TF2_POINTCLOUD_INTEGRATOR_H
#define MAP_BAG_ROS_TF2_POINTCLOUD_INTEGRATOR_H

#include "map_bag_ros/integrators/sensor.hpp"
#include "map_bag_ros/integrators/tf2_integrator_base.hpp"

#include <map_bag/integrators/wavefront/wavefront_integrator.hpp>

namespace map_bag_ros
{
namespace integrators
{
using map_bag::integrators::wavefront::WavefrontIntegratorSettings;

class Tf2WavefrontIntegrator : public map_bag::integrators::wavefront::WavefrontIntegrator,
                               public Tf2IntegratorBase
{
public:
  MAP_BAG_PTR_DEFINITIONS( Tf2WavefrontIntegrator );

  explicit Tf2WavefrontIntegrator(
      rclcpp::Node::SharedPtr node, map_bag::MapBag::SharedPtr map,
      WavefrontIntegratorSettings settings = {},
      const rclcpp::Duration &tf_timeout = rclcpp::Duration::from_seconds( 0.1 ) )
      : WavefrontIntegrator( std::move( map ), std::move( settings ) ),
        Tf2IntegratorBase( node, tf_timeout )
  {
  }

  void integrate( const map_bag::integrators::Sensor &sensor, const map_bag::PointCloud &cloud ) override
  {
    using namespace hector_math;
    const std::string &map_frame = mapBag()->frame();
    const std::string sensor_frame = sensor.frame_id.empty() ? cloud.header.frame : sensor.frame_id;
    const bool cloud_in_map = cloud.header.frame == map_frame;
    const bool sensor_in_map = sensor_frame == map_frame;
    if ( cloud_in_map && sensor_in_map ) {
      WavefrontIntegrator::integrate( sensor, cloud );
      return;
    }

    const rclcpp::Time stamp{
        std::chrono::duration_cast<std::chrono::nanoseconds>( cloud.header.stamp.time_since_epoch() )
            .count() };

    map_bag::PointCloud transformed_cloud;
    if ( cloud_in_map ) {
      transformed_cloud = cloud;
    } else {
      Eigen::Isometry3d cloud_to_map;
      if ( !getTransform( map_frame, cloud.header.frame, stamp, cloud_to_map ) )
        return;
      transformed_cloud = cloud_to_map * cloud;
      transformed_cloud.header.frame = map_frame;
    }

    map_bag::integrators::Sensor transformed_sensor;
    if ( sensor_in_map ) {
      transformed_sensor = sensor;
      transformed_sensor.frame_id = map_frame;
    } else {
      Eigen::Isometry3d sensor_to_map;
      if ( !getTransform( map_frame, sensor_frame, stamp, sensor_to_map ) )
        return;
      transformed_sensor = sensor_to_map * sensor;
      transformed_sensor.frame_id = map_frame;
    }

    WavefrontIntegrator::integrate( transformed_sensor, transformed_cloud );
  }
};
} // namespace integrators
} // namespace map_bag_ros

#endif // MAP_BAG_ROS_TF2_POINTCLOUD_INTEGRATOR_H
