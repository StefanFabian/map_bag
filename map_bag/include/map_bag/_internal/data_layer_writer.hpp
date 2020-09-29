//
// Created by stefan on 16.02.26.
//

#ifndef MAP_BAG_DATA_LAYER_WRITER_HPP
#define MAP_BAG_DATA_LAYER_WRITER_HPP

#include "map_bag/layers/writable_data_layer.hpp"

#include <stdexcept>

namespace map_bag
{

/*!
 * @brief Base class for type-erased data layer writer storage.
 */
class DataLayerWriterBase
{
public:
  using UniquePtr = std::unique_ptr<DataLayerWriterBase>;

  virtual ~DataLayerWriterBase() = default;

  virtual LayerBase::SharedPtr layer() = 0;

  virtual hector_math::BlockIndices updatedBlock() const = 0;

  virtual const std::string &layerName() const = 0;

protected:
  void setReadOnly( bool value ) { read_only_ = value; }

  bool read_only_ = false;

  friend class MapWriter;
};

/*!
 * @brief Provides write access to a DataLayer<T>.
 *
 * The DataLayerWriter provides write access to a data layer. It writes to the
 * backbuffer and tracks the updated block.
 */
template<typename T>
class DataLayerWriter : public DataLayerWriterBase
{
private:
  using MdSpanType = typename DataGrid<T>::MdSpanType;
  using ConstMdSpanType = typename DataGrid<T>::ConstMdSpanType;

  explicit DataLayerWriter( typename WritableDataLayer<T>::SharedPtr layer )
      : layer_( std::move( layer ) )
  {
  }

public:
  using UniquePtr = std::unique_ptr<DataLayerWriter<T>>;

  DataLayerWriter( DataLayerWriter && ) = delete;
  DataLayerWriter( const DataLayerWriter & ) = delete;

  ~DataLayerWriter() override = default;

  DataLayerWriter &operator=( const DataLayerWriter & ) = delete;
  DataLayerWriter &operator=( DataLayerWriter && ) = delete;

  Eigen::Index rows() const { return layer_->backbuffer().rows(); }

  Eigen::Index cols() const { return layer_->backbuffer().cols(); }

  T &operator()( const MapIndex &index ) { return ( *this )( index.row, index.col ); }

  const T &operator()( const MapIndex &index ) const { return ( *this )( index.row, index.col ); }

  T &operator()( Eigen::Index row, Eigen::Index col )
  {
    ensureWritable();
    assert( 0 <= row && row < rows() && 0 <= col && col < cols() );
    block_.includeInPlace( row, col );
    return layer_->backbuffer()( row, col );
  }

  const T &operator()( Eigen::Index row, Eigen::Index col ) const
  {
    return layer_->backbuffer()( row, col );
  }

  auto row( Eigen::Index row )
  {
    ensureWritable();
    assert( 0 <= row && row < rows() );
    block_.includeInPlace( { row, 0, 1, cols() } );
    return Kokkos::submdspan( layer_->backbuffer().view(), row, Kokkos::full_extent );
  }

  auto row( Eigen::Index row ) const
  {
    return Kokkos::submdspan( layer_->backbuffer().view(), row, Kokkos::full_extent );
  }

  auto col( Eigen::Index col )
  {
    ensureWritable();
    assert( 0 <= col && col < cols() );
    block_.includeInPlace( { 0, col, rows(), 1 } );
    return Kokkos::submdspan( layer_->backbuffer().view(), Kokkos::full_extent, col );
  }

  auto col( Eigen::Index col ) const
  {
    return Kokkos::submdspan( layer_->backbuffer().view(), Kokkos::full_extent, col );
  }

  auto block( Eigen::Index x, Eigen::Index y, Eigen::Index rows, Eigen::Index cols )
  {
    ensureWritable();
    assert( 0 <= x && x + rows <= this->rows() && 0 <= y && y + cols <= this->cols() );
    block_.includeInPlace( { x, y, rows, cols } );
    return Kokkos::submdspan( layer_->backbuffer().view(), std::pair{ x, x + rows },
                              std::pair{ y, y + cols } );
  }

  auto block( Eigen::Index x, Eigen::Index y, Eigen::Index rows, Eigen::Index cols ) const
  {
    return Kokkos::submdspan( layer_->backbuffer().view(), std::pair{ x, x + rows },
                              std::pair{ y, y + cols } );
  }

  DataGrid<T> &map()
  {
    ensureWritable();
    block_ = { 0, 0, rows(), cols() };
    return layer_->backbuffer();
  }

  const DataGrid<T> &map() const { return layer_->backbuffer(); }

  hector_math::BlockIndices updatedBlock() const override { return block_; }

  LayerBase::SharedPtr layer() override { return layer_; }

  const std::string &layerName() const override { return layer_->name(); }

private:
  //! @throws std::logic_error if a merge froze this map's layer data. Guards every mutating accessor.
  void ensureWritable() const
  {
    if ( read_only_ )
      throw std::logic_error(
          "Data layer " + layer_->name() +
          " is frozen by a merge; the merge must be the final data modification "
          "to this map before commit." );
  }

  typename WritableDataLayer<T>::SharedPtr layer_;
  hector_math::BlockIndices block_ = hector_math::BlockIndices::Empty();

  friend class MapWriter;
};
} // namespace map_bag

#endif // MAP_BAG_DATA_LAYER_WRITER_HPP
