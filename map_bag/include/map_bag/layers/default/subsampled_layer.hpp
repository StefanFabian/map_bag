//
// Created by Stefan Fabian on 24.02.26.
//

#ifndef MAP_BAG_SUBSAMPLED_LAYER_HPP
#define MAP_BAG_SUBSAMPLED_LAYER_HPP

#include "map_bag/layers/derived_layer.hpp"

namespace map_bag
{

enum class SubsamplingFilter { Min, Max, Average, Median };

template<SubsamplingFilter F>
class SubsampledMapLayer : public DerivedMapLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( SubsampledMapLayer );

  SubsampledMapLayer( const Map *map, std::string name, std::string source_layer,
                      int resolution_factor, float initial_value = UnknownValue );

  hector_math::BlockIndices update( const hector_math::BlockIndices &block ) override;

private:
  float applyFilter( const hector_math::GridMapf &source, Eigen::Index base_row,
                     Eigen::Index base_col, Eigen::Index src_rows, Eigen::Index src_cols ) const;

  std::string source_layer_;
  int resolution_factor_;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class SubsampledMapBagLayer : public DerivedMapBagLayer
{
public:
  MAP_BAG_PTR_DEFINITIONS( SubsampledMapBagLayer );

  explicit SubsampledMapBagLayer( std::string source_layer, int resolution_factor,
                                  SubsamplingFilter filter = SubsamplingFilter::Average,
                                  std::string name = "", float initial_value = UnknownValue );

  LayerBase::SharedPtr createLayer( const std::shared_ptr<const Map> &map ) override;

  int resolutionFactor() const override { return resolution_factor_; }

private:
  std::string source_layer_;
  int resolution_factor_;
  SubsamplingFilter filter_;
  float initial_value_;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace map_bag

#endif // MAP_BAG_SUBSAMPLED_LAYER_HPP
