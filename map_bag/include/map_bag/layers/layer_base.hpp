//
// Created by stefan on 16.02.26.
//

#ifndef MAP_BAG_LAYER_BASE_HPP
#define MAP_BAG_LAYER_BASE_HPP

#include "map_bag/events/map_layer_update_provider.hpp"

namespace map_bag
{
class Map;

enum class LayerType { Writable, Derived };

class LayerBase : public MapLayerUpdateProvider
{
public:
  MAP_BAG_PTR_DEFINITIONS( LayerBase );

  LayerBase( const Map *map, std::string name, LayerType type = LayerType::Writable );

  //! Constructor for layers with a resolution factor > 1. The layer's resolution will be
  //! map->resolution() * resolution_factor. Resolution factors have to be powers of 2.
  LayerBase( const Map *map, std::string name, int resolution_factor,
             LayerType type = LayerType::Writable );

  // Disable copy or move construction and assignment
  LayerBase( const LayerBase &other ) = delete;
  LayerBase( LayerBase &&other ) = delete;
  LayerBase &operator=( const LayerBase &other ) = delete;
  LayerBase &operator=( LayerBase &&other ) = delete;

  ~LayerBase() override = default;

  const Map *map() const { return map_; }

  const std::string &name() const { return name_; }

  virtual Eigen::Index rows() const = 0;

  virtual Eigen::Index cols() const = 0;

  double resolution() const { return resolution_; }

  int resolutionFactor() const { return resolution_factor_; }

  map_bag::clock::time_point timestamp() const { return last_update_time_; }

  bool isDerived() const { return type_ == LayerType::Derived; }

  bool isWritable() const { return type_ == LayerType::Writable; }

  LayerType type() const { return type_; }

  virtual size_t getMemoryUsage() const = 0;

private:
  //! Internal function to resize a layer. Do not use.
  virtual void _resize( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index row_offset,
                        Eigen::Index col_offset ) = 0;

  //! Internal function to commit staged changes to the layer's data buffer. Does NOT notify
  //! listeners; notification is deferred to _notifyUpdate so callbacks never run while the map's
  //! data mutex is held. Do not use.
  virtual void _finishUpdate( hector_math::BlockIndices block ) = 0;

  //! Fires this layer's update listeners for the given block. Call only after the map's data mutex
  //! has been released so a subscriber may re-lock the map without deadlocking. Do not use.
  void _notifyUpdate( hector_math::BlockIndices block );

  std::string name_;
  const Map *map_ = nullptr;
  double resolution_;
  int resolution_factor_;
  LayerType type_;
  map_bag::clock::time_point last_update_time_;

  friend class Map;
  friend class MapWriter;
};
} // namespace map_bag

#endif // MAP_BAG_LAYER_BASE_HPP
