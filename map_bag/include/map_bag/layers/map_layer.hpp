//
// Created by stefan on 24.04.24.
//

#ifndef MAP_BAG_MAP_LAYER_HPP
#define MAP_BAG_MAP_LAYER_HPP

#include "map_bag/layers/layer_base.hpp"
#include "map_bag/math/interpolation.hpp"

#include <shared_mutex>

namespace map_bag
{
class Map;

class MapLayer : public LayerBase
{
public:
  MAP_BAG_PTR_DEFINITIONS( MapLayer );

  MapLayer( const Map *map, std::string name, const hector_math::GridMapf &data,
            float initial_value_, LayerType type = LayerType::Writable );

  MapLayer( const Map *map, std::string name, const hector_math::GridMapf &data,
            float initial_value_, int resolution_factor, LayerType type = LayerType::Writable );

  // Disable copy or move construction and assignment
  MapLayer( const MapLayer &other ) = delete;
  MapLayer( MapLayer &&other ) = delete;
  MapLayer &operator=( const MapLayer &other ) = delete;
  MapLayer &operator=( MapLayer &&other ) = delete;

  ~MapLayer() override = default;

  Eigen::Index rows() const override { return data_.rows(); }

  Eigen::Index cols() const override { return data_.cols(); }

  //! Access a cell using a base-resolution MapIndex. The index is automatically scaled by the
  //! layer's resolution factor, so the same MapIndex from Map::getIndexAt() works for all layers.
  float operator()( const MapIndex &index ) const { return getValueAt( index ); }

  //! Direct access to the layer's own grid. Row and col are in the layer's own coordinate space.
  float operator()( Eigen::Index row, Eigen::Index col ) const { return data_( row, col ); }

  float getValueAt( const MapIndex &index ) const;

  float getValueAt( const hector_math::Vector2d &location ) const;

  float getValueAt( const hector_math::Vector3d &location ) const;

  float interpolateValueAt( const MapRealIndex &index,
                            InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  float interpolateValueAt( const hector_math::Vector2d &location,
                            InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  float interpolateValueAt( const hector_math::Vector3d &location,
                            InterpolationMethod method = InterpolationMethod::Bilinear ) const;

  Eigen::Ref<const hector_math::GridMap<float>> data() const { return data_; }

  size_t getMemoryUsage() const override;

protected:
  const float initial_value_;

  hector_math::GridMapf &backbuffer() { return back_buffer_; }

  const hector_math::GridMapf &backbuffer() const { return back_buffer_; }

private:
  //! Internal function to resize a layer. Do not use.
  void _resize( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index row_offset,
                Eigen::Index col_offset ) override;

  //! Internal function to apply changes. Do not use.
  void _finishUpdate( hector_math::BlockIndices block ) override;

  hector_math::GridMapf data_;
  //! Back backbuffer to allow editing in background while map is used.
  hector_math::GridMapf back_buffer_;

  friend class Map;
  friend class MapWriter;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
} // namespace map_bag

#endif // MAP_BAG_MAP_LAYER_HPP
