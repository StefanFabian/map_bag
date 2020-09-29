//
// Created by Stefan Fabian on 19.10.23.
//

#ifndef MAP_BAG_INTEGRATOR_SETTINGS_HPP
#define MAP_BAG_INTEGRATOR_SETTINGS_HPP

#include <cmath>

namespace map_bag
{
namespace integrators
{

struct IntegratorSettings {
  virtual ~IntegratorSettings() = default;

  // Maximum size of single layers in m in x and y direction
  double max_map_size = 50.0;
  // Maximum height difference to still be considered the same elevation
  double max_height_difference_up = 3.5;
  double max_height_difference_down = -1;
  bool force_single_map = false;
  // Enables debug output and visualization for the integrator.
  // This may significantly reduce performance and should only be used for debugging.
  bool enable_debug = false;
};

} // namespace integrators
} // namespace map_bag

#endif // MAP_BAG_INTEGRATOR_SETTINGS_HPP
