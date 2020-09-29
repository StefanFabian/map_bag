//
// Created by stefan on 27.08.24.
//

#ifndef MAP_BAG_OBSTACLE_DISTANCE_LAYER_HPP
#define MAP_BAG_OBSTACLE_DISTANCE_LAYER_HPP

#include "map_bag/layers/derived_layer.hpp"

namespace map_bag
{
struct ObstacleDistanceLayerParameters : public DerivedLayerParameters {
  //! A value in the base layer that is greater than the obstacle_threshold is considered an obstacle.
  float obstacle_threshold;
};

class ObstacleDistanceMapLayer : public DerivedMapLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( ObstacleDistanceMapLayer );

  ObstacleDistanceMapLayer( const Map *map, std::string name, float obstacle_threshold,
                            std::string base_layer, float initial_value );

  hector_math::BlockIndices update( const hector_math::BlockIndices &block ) override;

private:
  hector_math::BlockIndices updateParameters( const DerivedLayerParameters &parameters ) override;

  std::string base_layer_;
  float obstacle_threshold_;
};

//! Computes the obstacle distance transform for a step layer.
class ObstacleDistanceMapBagLayer : public DerivedMapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( ObstacleDistanceMapBagLayer );

  /*!
   * Creates an obstacle-distance-transformed MapBagLayer. Can be added using the MapBag::addLayer or
   * MapBagWriter::addLayer methods.
   * @param obstacle_threshold The threshold over which to consider a cell in the step_layer an obstacle.
   * @param step_layer The layer that is used to determine obstacles.
   * @param name The name of the resulting layer.
   * @param initial_value The value for fields for which a value can not be computed (e.g. because all
   *                      there are no obstacles in the step layer).
   */
  explicit ObstacleDistanceMapBagLayer( float obstacle_threshold, std::string step_layer = "step",
                                        std::string name = "obstacle_distance",
                                        float initial_value = UnknownValue );

  LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) override;

private:
  //! This method is exposed via the MapBagWriter.
  void updateParameters( const DerivedLayerParameters &parameters ) override;

  std::string base_layer_;
  float obstacle_threshold_;
  float initial_value_;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace map_bag

#endif // MAP_BAG_OBSTACLE_DISTANCE_LAYER_HPP
