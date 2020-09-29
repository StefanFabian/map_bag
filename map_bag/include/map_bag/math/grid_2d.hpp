//
// Created by stefan on 08.04.26.
//

#ifndef MAP_BAG_GRID_2D_HPP
#define MAP_BAG_GRID_2D_HPP

#include <Eigen/Core>
#include <array>
#include <hector_math/types/eigen.h>
#include <memory>
#include <type_traits>

namespace map_bag
{

template<typename T, int Rows = Eigen::Dynamic, int Cols = Eigen::Dynamic>
class Grid2D
{
  static constexpr bool kRowsDynamic = Rows == Eigen::Dynamic;
  static constexpr bool kColsDynamic = Cols == Eigen::Dynamic;
  static constexpr bool kFullyStatic = !kRowsDynamic && !kColsDynamic;
  // Inline storage for small fully-static grids, heap otherwise.
  static constexpr bool kInline = kFullyStatic && ( Rows * Cols * sizeof( T ) <= 2048 );
  using Container = std::conditional_t<kInline, std::array<T, ( kFullyStatic ? Rows * Cols : 1 )>,
                                       std::unique_ptr<T[]>>;

public:
  //! A fully-static grid is sized to its fixed extents; any grid with a dynamic extent starts empty
  //! and must be sized via a runtime constructor or resize().
  Grid2D()
  {
    if constexpr ( !kRowsDynamic )
      rows_ = Rows;
    if constexpr ( !kColsDynamic )
      cols_ = Cols;
  }

  //! Initializes all cells to the given value.
  template<bool Enable = kFullyStatic, std::enable_if_t<Enable, int> = 0>
  explicit Grid2D( const T &value = T{} ) : Grid2D()
  {
    if constexpr ( kInline ) {
      data_.fill( value );
    } else {
      data_ = std::make_unique<T[]>( static_cast<std::size_t>( rows_ * cols_ ) );
      std::fill_n( data_.get(), rows_ * cols_, value );
    }
  }

  //! Sizes the single dynamic extent. Available only when exactly one extent is dynamic.
  template<bool Enable = ( kRowsDynamic != kColsDynamic ), std::enable_if_t<Enable, int> = 0>
  explicit Grid2D( Eigen::Index count, const T &value = T{} )
  {
    if constexpr ( kRowsDynamic ) {
      rows_ = count;
      cols_ = Cols;
    } else {
      rows_ = Rows;
      cols_ = count;
    }
    data_ = std::make_unique<T[]>( static_cast<std::size_t>( rows_ * cols_ ) );
    std::fill_n( data_.get(), rows_ * cols_, value );
  }

  //! Sizes both extents. Available only when both extents are dynamic.
  template<bool Enable = ( kRowsDynamic && kColsDynamic ), std::enable_if_t<Enable, int> = 0>
  Grid2D( Eigen::Index rows, Eigen::Index cols, const T &value = T{} )
      : rows_( rows ), cols_( cols )
  {
    data_ = std::make_unique<T[]>( static_cast<std::size_t>( rows_ * cols_ ) );
    std::fill_n( data_.get(), rows_ * cols_, value );
  }

  Grid2D( const Grid2D &other )
  {
    rows_ = other.rows_;
    cols_ = other.cols_;
    if constexpr ( kInline ) {
      data_ = other.data_;
    } else {
      data_ = std::make_unique<T[]>( static_cast<std::size_t>( rows_ * cols_ ) );
      std::copy_n( other.data_.get(), rows_ * cols_, data_.get() );
    }
  }

  //! Moves storage out of @p other and leaves it in a valid empty state (dynamic extents reset to
  //! 0, so the moved-from grid never reports a size its now-null storage cannot back).
  Grid2D( Grid2D &&other ) noexcept
      : data_( std::move( other.data_ ) ), rows_( other.rows_ ), cols_( other.cols_ )
  {
    if constexpr ( kRowsDynamic )
      other.rows_ = 0;
    if constexpr ( kColsDynamic )
      other.cols_ = 0;
  }

  Grid2D &operator=( const Grid2D &other )
  {
    if ( this == &other )
      return *this;
    rows_ = other.rows_;
    cols_ = other.cols_;
    if constexpr ( kInline ) {
      data_ = other.data_;
    } else {
      data_ = std::make_unique<T[]>( static_cast<std::size_t>( rows_ * cols_ ) );
      std::copy_n( other.data_.get(), rows_ * cols_, data_.get() );
    }
    return *this;
  }

  Grid2D &operator=( Grid2D &&other ) noexcept
  {
    if ( this == &other )
      return *this;
    data_ = std::move( other.data_ );
    rows_ = other.rows_;
    cols_ = other.cols_;
    if constexpr ( kRowsDynamic )
      other.rows_ = 0;
    if constexpr ( kColsDynamic )
      other.cols_ = 0;
    return *this;
  }

  T &operator()( Eigen::Index row, Eigen::Index col )
  {
    assert( row >= 0 && row < rows_ && col >= 0 && col < cols_ );
    return data_[col * rows_ + row];
  }

  const T &operator()( Eigen::Index row, Eigen::Index col ) const
  {
    assert( row >= 0 && row < rows_ && col >= 0 && col < cols_ );
    return data_[col * rows_ + row];
  }

  Eigen::Index rows() const noexcept { return rows_; }

  Eigen::Index cols() const noexcept { return cols_; }

  void fill( const T &value )
  {
    if constexpr ( kInline ) {
      std::fill_n( data_.begin(), rows_ * cols_, value );
    } else {
      std::fill_n( data_.get(), rows_ * cols_, value );
    }
  }

  template<int R = Rows, int C = Cols,
           std::enable_if_t<R == Eigen::Dynamic && C == Eigen::Dynamic, int> = 0>
  void resize( Eigen::Index new_rows, Eigen::Index new_cols, Eigen::Index r_off, Eigen::Index c_off,
               const T &value = T{} )
  {
    const auto start_row = std::max<Eigen::Index>( 0, -r_off );
    const auto start_col = std::max<Eigen::Index>( 0, -c_off );

    const auto end_row = std::min<Eigen::Index>( rows_, new_rows - r_off );
    const auto end_col = std::min<Eigen::Index>( cols_, new_cols - c_off );
    Grid2D new_grid( new_rows, new_cols, value );
    for ( Eigen::Index col = start_col; col < end_col; ++col ) {
      for ( Eigen::Index row = start_row; row < end_row; ++row ) {
        new_grid( row + r_off, col + c_off ) = std::move( data_[col * rows_ + row] );
      }
    }
    *this = std::move( new_grid );
  }

  template<int R = Rows, int C = Cols,
           std::enable_if_t<R == Eigen::Dynamic && C != Eigen::Dynamic, int> = 0>
  void resize( Eigen::Index new_rows, Eigen::Index row_off, const T &value = T{} )
  {
    const auto start_row = std::max<Eigen::Index>( 0, -row_off );
    const auto end_row = std::min<Eigen::Index>( rows_, new_rows - row_off );
    Grid2D new_grid( new_rows, value );
    for ( Eigen::Index col = 0; col < cols_; ++col ) {
      for ( Eigen::Index row = start_row; row < end_row; ++row ) {
        new_grid( row + row_off, col ) = std::move( data_[col * rows_ + row] );
      }
    }
    *this = std::move( new_grid );
  }

  template<int R = Rows, int C = Cols,
           std::enable_if_t<R != Eigen::Dynamic && C == Eigen::Dynamic, int> = 0>
  void resize( Eigen::Index new_cols, Eigen::Index col_off, const T &value = T{} )
  {
    const auto start_col = std::max<Eigen::Index>( 0, -col_off );
    const auto end_col = std::min<Eigen::Index>( cols_, new_cols - col_off );
    Grid2D new_grid( new_cols, value );
    for ( Eigen::Index col = start_col; col < end_col; ++col ) {
      for ( Eigen::Index row = 0; row < rows_; ++row ) {
        new_grid( row, col + col_off ) = std::move( data_[col * rows_ + row] );
      }
    }
    *this = std::move( new_grid );
  }

private:
  Container data_;
  Eigen::Index rows_ = 0;
  Eigen::Index cols_ = 0;

  template<typename U, int, int>
  friend class Grid2D;
};

template<typename T, typename Functor>
void iterateGrid2D( const Grid2D<T> &grid, Functor &&functor )
{
  const Eigen::Index cols = grid.cols();
  const Eigen::Index rows = grid.rows();
  for ( Eigen::Index y = 0; y < cols; ++y ) {
    for ( Eigen::Index x = 0; x < rows; ++x ) { functor( x, y ); }
  }
}

//! Convenience iterator to efficiently iterate over all indices in a Grid2D in a for each loop.
template<typename T>
class Grid2DIndexIterator
{
public:
  explicit Grid2DIndexIterator( const Grid2D<T> &grid ) : block_( 0, 0, grid.rows(), grid.cols() )
  {
  }

  explicit Grid2DIndexIterator( const hector_math::BlockIndices &block ) : block_( block ) { }

  struct iterator;

  iterator begin() { return iterator( block_, block_.x0, block_.y0 ); }

  iterator end() { return iterator( block_, block_.x0, block_.y0 + block_.cols ); }

private:
  const hector_math::BlockIndices block_;
};

// ITERATOR CLASSES

template<typename T>
struct Grid2DIndexIterator<T>::iterator {
  iterator( const hector_math::BlockIndices &block, Eigen::Index row, Eigen::Index col )
      : index( row, col ), block_( block )
  {
  }

  hector_math::Index2D index;

  const hector_math::Index2D &operator*() const { return index; }

  bool operator!=( const iterator &other ) const
  {
    return index.row != other.index.row || index.col != other.index.col;
  }

  iterator operator++()
  {
    if ( ++index.row >= block_.x0 + block_.rows ) {
      index.row = block_.x0;
      ++index.col;
    }
    return *this;
  }

private:
  const hector_math::BlockIndices block_;
};
} // namespace map_bag

#endif // MAP_BAG_GRID_2D_HPP
