//
// Created by stefan on 27.08.24.
//

#ifndef MAP_BAG_STEP_LAYER_HPP
#define MAP_BAG_STEP_LAYER_HPP

#include "map_bag/layers/derived_layer.hpp"

namespace map_bag
{
struct StepLayerParameters : public DerivedLayerParameters {
  StepLayerParameters( int window_size = 3 ) : window_size( window_size ) { }

  //! The window size of the step filter when going over the layer data.
  //! Has to be odd. E.g. size of 3 looks at immediate neighbours.
  int window_size;
};

class StepMapLayer : public DerivedMapLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( StepMapLayer );

  StepMapLayer( const Map *map, std::string name, int window_size, std::string base_layer,
                float initial_value, bool use_absolute_difference = true );

  hector_math::BlockIndices update( const hector_math::BlockIndices &block ) override;

private:
  hector_math::BlockIndices updateParameters( const DerivedLayerParameters &parameters ) override;

  std::string base_layer_;
  int window_size_;
  bool use_absolute_difference_;
};

//! Applies a step filter to the base layer computing the (signed/absolute) maximum difference for
//! each field to each value in the given window around the field.
class StepMapBagLayer : public DerivedMapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( StepMapBagLayer );

  /*!
   * Creates a step filtered MapBagLayer. Can be added using the MapBag::addLayer or
   * MapBagWriter::addLayer methods.
   * @param window_size The window size of the mean filter. Has to be odd.
   * @param base_layer The layer that is filtered.
   * @param name The name of the resulting layer.
   * @param initial_value The value for fields for which a value can not be computed (e.g. because
   * all fields in the given window around a field are unknown).
   * @param use_absolute_difference If true, the absolute difference is computed
   */
  explicit StepMapBagLayer( int window_size = 3, std::string base_layer = "elevation",
                            std::string name = "step", float initial_value = UnknownValue,
                            bool use_absolute_difference = true );

  LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) override;

private:
  //! This method is exposed via the MapBagWriter.
  void updateParameters( const DerivedLayerParameters &parameters ) override;

  std::string base_layer_;
  int window_size_;
  float initial_value_;
  bool use_absolute_difference_;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace map_bag

#endif // MAP_BAG_STEP_LAYER_HPP
