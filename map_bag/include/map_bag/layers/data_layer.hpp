//
// Created by stefan on 16.02.26.
//

#ifndef MAP_BAG_DATA_LAYER_HPP
#define MAP_BAG_DATA_LAYER_HPP

#include "map_bag/layers/layer_base.hpp"
#include "map_bag/map.hpp"
#include "map_bag/third_party/mdspan.hpp"

#include <algorithm>
#include <vector>

namespace map_bag
{

/*!
 * @brief Owning 2D grid of arbitrary typed data, backed by std::vector<T> and accessed via mdspan.
 *
 * Replaces hector_math::GridMap<T> (Eigen::Array) for DataLayer storage where T
 * can be any type, not just arithmetic types supported by Eigen.
 */
template<typename T>
class DataGrid
{
public:
  using MdSpanType = Kokkos::mdspan<T, Kokkos::dextents<Eigen::Index, 2>>;
  using ConstMdSpanType = Kokkos::mdspan<const T, Kokkos::dextents<Eigen::Index, 2>>;

  DataGrid() = default;

  DataGrid( Eigen::Index rows, Eigen::Index cols, const T &value )
      : rows_( rows ), cols_( cols ), storage_( static_cast<size_t>( rows * cols ), value )
  {
  }

  DataGrid( const DataGrid & ) = default;
  DataGrid( DataGrid && ) = default;
  DataGrid &operator=( const DataGrid & ) = default;
  DataGrid &operator=( DataGrid && ) = default;

  Eigen::Index rows() const { return rows_; }

  Eigen::Index cols() const { return cols_; }

  Eigen::Index size() const { return rows_ * cols_; }

  T &operator()( Eigen::Index row, Eigen::Index col )
  {
    return storage_[static_cast<size_t>( row * cols_ + col )];
  }

  const T &operator()( Eigen::Index row, Eigen::Index col ) const
  {
    return storage_[static_cast<size_t>( row * cols_ + col )];
  }

  MdSpanType view() { return MdSpanType( storage_.data(), rows_, cols_ ); }

  ConstMdSpanType view() const { return ConstMdSpanType( storage_.data(), rows_, cols_ ); }

  T *data() { return storage_.data(); }

  const T *data() const { return storage_.data(); }

private:
  Eigen::Index rows_ = 0;
  Eigen::Index cols_ = 0;
  std::vector<T> storage_;
};

/*!
 * @brief A layer that stores a templated data value per cell.
 *
 * Unlike MapLayer which stores float values in an Eigen matrix, DataLayer stores
 * arbitrary typed data in a DataGrid<T> (std::vector with mdspan-based 2D access).
 * No interpolation or unknown-value concept is provided.
 */
template<typename T>
class DataLayer : public LayerBase
{
public:
  MAP_BAG_PTR_DEFINITIONS( DataLayer<T> );

  using MdSpanType = typename DataGrid<T>::MdSpanType;
  using ConstMdSpanType = typename DataGrid<T>::ConstMdSpanType;

  DataLayer( const Map *map, std::string name, Eigen::Index rows, Eigen::Index cols,
             const T &initial_value, LayerType type = LayerType::Writable )
      : LayerBase( map, std::move( name ), type ), initial_value_( initial_value ),
        data_( rows, cols, initial_value )
  {
    back_buffer_ = data_;
  }

  DataLayer( const Map *map, std::string name, Eigen::Index rows, Eigen::Index cols,
             const T &initial_value, int resolution_factor, LayerType type = LayerType::Writable )
      : LayerBase( map, std::move( name ), resolution_factor, type ),
        initial_value_( initial_value ), data_( rows, cols, initial_value )
  {
    back_buffer_ = data_;
  }

  ~DataLayer() override = default;

  Eigen::Index rows() const override { return data_.rows(); }

  Eigen::Index cols() const override { return data_.cols(); }

  //! Returns the value at the given index with respect to the layer's resolution factor.
  const T &operator()( const MapIndex &index ) const { return getValueAt( index ); }

  //! Raw access to the value at the given row and column. Does not use the layer's resolution factor.
  const T &operator()( Eigen::Index row, Eigen::Index col ) const { return data_( row, col ); }

  //! Returns the value at the given index with respect to the layer's resolution factor.
  const T &getValueAt( const MapIndex &index ) const
  {
    assert( index.row >= 0 && index.col >= 0 );
    const int rf = this->resolutionFactor();
    return data_( index.row / rf, index.col / rf );
  }

  const T &getValueAt( const hector_math::Vector2d &location ) const
  {
    MapIndex index;
    if ( !map()->getIndexAt( location, index ) )
      return initial_value_;
    return getValueAt( index );
  }

  ConstMdSpanType data() const { return data_.view(); }

  ConstMdSpanType backbuffer() const { return back_buffer_.view(); }

  const T &initialValue() const { return initial_value_; }

  size_t getMemoryUsage() const override
  {
    size_t memory_usage = sizeof( DataLayer<T> );
    memory_usage += data_.size() * sizeof( T );
    memory_usage += back_buffer_.size() * sizeof( T );
    memory_usage += name().capacity();
    return memory_usage;
  }

  // Members are ordered to match the constructor's initialization order.
protected:
  const T initial_value_;

  DataGrid<T> &backbuffer() { return back_buffer_; }

private:
  DataGrid<T> data_;
  DataGrid<T> back_buffer_;

  void _resize( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index row_offset,
                Eigen::Index col_offset ) override
  {
    assert( row_offset >= 0 && col_offset >= 0 );
    assert( back_buffer_.rows() + row_offset <= new_rows &&
            back_buffer_.cols() + col_offset <= new_cols );
    DataGrid<T> resized( new_rows, new_cols, initial_value_ );
    for ( Eigen::Index r = 0; r < back_buffer_.rows(); ++r ) {
      for ( Eigen::Index c = 0; c < back_buffer_.cols(); ++c ) {
        resized( row_offset + r, col_offset + c ) = back_buffer_( r, c );
      }
    }
    back_buffer_ = std::move( resized );
  }

  void _finishUpdate( hector_math::BlockIndices block ) override
  {
    if ( data_.rows() != back_buffer_.rows() || data_.cols() != back_buffer_.cols() ) {
      data_ = back_buffer_;
      return;
    }
    for ( Eigen::Index r = block.x0; r < block.x0 + block.rows; ++r ) {
      for ( Eigen::Index c = block.y0; c < block.y0 + block.cols; ++c ) {
        data_( r, c ) = back_buffer_( r, c );
      }
    }
  }

  friend class Map;
  friend class MapWriter;
};

} // namespace map_bag

#endif // MAP_BAG_DATA_LAYER_HPP
