//
// Created by stefan on 24.04.24.
//

#ifndef MAP_BAG_MAP_WRITER_2D_HPP
#define MAP_BAG_MAP_WRITER_2D_HPP

#include "map_bag/layers/writable_layer.hpp"

namespace map_bag
{

/*!
 * @brief Provides write access to a elevation layer.
 *
 * The MapLayerWriter provides write access to a map layer. It is used to write data to the
 * elevation layer and automatically updates the layer when the writer goes out of scope.
 */
class MapLayerWriter
{
  friend class WritableMapLayer;

private:
  explicit MapLayerWriter( WritableMapLayer::SharedPtr layer );

public:
  using UniquePtr = std::unique_ptr<MapLayerWriter>;

  MapLayerWriter( MapLayerWriter && ) = delete;
  MapLayerWriter( const MapLayerWriter & ) = delete;

  ~MapLayerWriter();

  MapLayerWriter &operator=( const MapLayerWriter & ) = delete;
  MapLayerWriter &operator=( MapLayerWriter && ) = default;

  //! Returns the number of rows in the layer during editing.
  Eigen::Index rows();
  Eigen::Index cols();

  float &operator()( const MapIndex &index );
  const float &operator()( const MapIndex &index ) const;
  float &operator()( Eigen::Index row, Eigen::Index col );
  const float &operator()( Eigen::Index row, Eigen::Index col ) const;

  Eigen::Block<hector_math::GridMapf, 1, Eigen::Dynamic> row( Eigen::Index row );
  Eigen::Block<const hector_math::GridMapf, 1, Eigen::Dynamic> row( Eigen::Index row ) const;
  Eigen::Block<hector_math::GridMapf, Eigen::Dynamic, 1, true> col( Eigen::Index col );
  Eigen::Block<const hector_math::GridMapf, Eigen::Dynamic, 1, true> col( Eigen::Index col ) const;

  Eigen::Block<hector_math::GridMapf> block( Eigen::Index x, Eigen::Index y, Eigen::Index rows,
                                             Eigen::Index cols );
  Eigen::Block<const hector_math::GridMapf> block( Eigen::Index x, Eigen::Index y,
                                                   Eigen::Index rows, Eigen::Index cols ) const;

  hector_math::GridMapf &map();
  const hector_math::GridMapf &map() const;

  const WritableMapLayer::SharedPtr &layer();

  //! @return The block that was updated during the write operation so far.
  hector_math::BlockIndices updatedBlock() const { return block_; }

private:
  void setReadOnly( bool value ) { read_only_ = value; }

  //! @throws std::logic_error if a merge froze this map's layer data. Guards every mutating accessor.
  void ensureWritable() const;

  WritableMapLayer::SharedPtr layer_;
  bool read_only_ = false;
  hector_math::BlockIndices block_ = hector_math::BlockIndices::Empty();

  friend class MapWriter;
};
} // namespace map_bag

#endif // MAP_BAG_MAP_WRITER_2D_HPP
