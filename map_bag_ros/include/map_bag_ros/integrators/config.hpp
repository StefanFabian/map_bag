//
// Created by Stefan Fabian.
//

#ifndef MAP_BAG_ROS_INTEGRATORS_CONFIG_HPP
#define MAP_BAG_ROS_INTEGRATORS_CONFIG_HPP

#include "map_bag_ros/integrators/sensor.hpp"
#include <map_bag/integrators/integrator_settings.hpp>
#include <map_bag/integrators/wavefront/wavefront_integrator_settings.hpp>
#include <yaml-cpp/yaml.h>

namespace map_bag_ros::integrators
{

void loadIntegratorSettings( const YAML::Node &config,
                             map_bag::integrators::IntegratorSettings &settings );

void loadWavefrontIntegratorSettings(
    const YAML::Node &config, map_bag::integrators::wavefront::WavefrontIntegratorSettings &settings );

//! Load a Sensor from a YAML node. Required keys: "topic", "type".
//! Others depend on sensor type.
//! @throws YAML::Exception on missing required keys or invalid types.
void loadSensor( const YAML::Node &node, Sensor &s );

} // namespace map_bag_ros::integrators

#endif // MAP_BAG_ROS_INTEGRATORS_CONFIG_HPP
