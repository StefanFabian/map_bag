//
// Created by stefan on 08.04.26.
//

#ifndef MAP_BAG_EDGE_GRID_2D_HPP
#define MAP_BAG_EDGE_GRID_2D_HPP

#include <Eigen/Core>
#include <array>
#include <hector_math/types/eigen.h>
#include <memory>
#include <type_traits>

namespace map_bag
{

template<typename T, int Rows = Eigen::Dynamic, int Cols = Eigen::Dynamic>
class EdgeGrid2D
{
  static constexpr bool kRowsDynamic = Rows == Eigen::Dynamic;
  static constexpr bool kColsDynamic = Cols == Eigen::Dynamic;
  static constexpr bool kFullyStatic = !kRowsDynamic && !kColsDynamic;
  // Inline storage for small fully-static grids, heap otherwise.
  static constexpr bool kInline = kFullyStatic && ( 2 * ( Rows + Cols - 2 ) * sizeof( T ) <= 2048 );
  using Container =
      std::conditional_t<kInline, std::array<T, ( kFullyStatic ? 2 * ( Rows + Cols - 2 ) : 1 )>,
                         std::unique_ptr<T[]>>;

public:
  //! A fully-static grid is sized to its fixed extents; any grid with a dynamic extent starts empty
  //! and must be sized via a runtime constructor or resize().
  EdgeGrid2D()
  {
    if constexpr ( !kRowsDynamic )
      rows_ = Rows;
    if constexpr ( !kColsDynamic )
      cols_ = Cols;
  }

  //! Initializes all cells to the given value.
  template<bool Enable = kFullyStatic, std::enable_if_t<Enable, int> = 0>
  explicit EdgeGrid2D( const T &value = T{} ) : EdgeGrid2D()
  {
    if constexpr ( kInline ) {
      data_.fill( value );
    } else {
      data_ = std::make_unique<T[]>( size() );
      std::fill_n( data_.get(), size(), value );
    }
  }

  //! Sizes the single dynamic extent. Available only when exactly one extent is dynamic.
  template<bool Enable = ( kRowsDynamic != kColsDynamic ), std::enable_if_t<Enable, int> = 0>
  explicit EdgeGrid2D( Eigen::Index count, const T &value = T{} )
  {
    if constexpr ( kRowsDynamic ) {
      rows_ = count;
      cols_ = Cols;
    } else {
      rows_ = Rows;
      cols_ = count;
    }
    data_ = std::make_unique<T[]>( size() );
    std::fill_n( data_.get(), size(), value );
  }

  //! Sizes both extents. Available only when both extents are dynamic.
  template<bool Enable = ( kRowsDynamic && kColsDynamic ), std::enable_if_t<Enable, int> = 0>
  EdgeGrid2D( Eigen::Index rows, Eigen::Index cols, const T &value = T{} )
      : rows_( rows ), cols_( cols )
  {
    data_ = std::make_unique<T[]>( size() );
    std::fill_n( data_.get(), size(), value );
  }

  EdgeGrid2D( const EdgeGrid2D &other )
  {
    rows_ = other.rows_;
    cols_ = other.cols_;
    if constexpr ( kInline ) {
      data_ = other.data_;
    } else {
      data_ = std::make_unique<T[]>( size() );
      std::copy_n( other.data_.get(), size(), data_.get() );
    }
  }

  //! Moves storage out of @p other and leaves it in a valid empty state (dynamic extents reset to
  //! 0, so the moved-from grid never reports a size its now-null storage cannot back).
  EdgeGrid2D( EdgeGrid2D &&other ) noexcept
      : data_( std::move( other.data_ ) ), rows_( other.rows_ ), cols_( other.cols_ )
  {
    if constexpr ( kRowsDynamic )
      other.rows_ = 0;
    if constexpr ( kColsDynamic )
      other.cols_ = 0;
  }

  EdgeGrid2D &operator=( const EdgeGrid2D &other )
  {
    if ( this == &other )
      return *this;
    rows_ = other.rows_;
    cols_ = other.cols_;
    if constexpr ( kInline ) {
      data_ = other.data_;
    } else {
      data_ = std::make_unique<T[]>( size() );
      std::copy_n( other.data_.get(), size(), data_.get() );
    }
    return *this;
  }

  EdgeGrid2D &operator=( EdgeGrid2D &&other ) noexcept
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
    assert( ( row == 0 || row == rows_ - 1 || col == 0 || col == cols_ - 1 ) &&
            "EdgeGrid2D only stores edge values" );
    return col == 0           ? data_[row]
           : row == 0         ? data_[rows_ + col - 1]
           : col == cols_ - 1 ? data_[rows_ + cols_ + row - 2]
                              : data_[rows_ + cols_ + rows_ + col - 3];
  }

  const T &operator()( Eigen::Index row, Eigen::Index col ) const
  {
    return const_cast<EdgeGrid2D *>( this )->operator()( row, col );
  }

  Eigen::Index rows() const noexcept { return rows_; }

  Eigen::Index cols() const noexcept { return cols_; }

  size_t size() const { return std::max<ssize_t>( 0, 2 * ( rows_ + cols_ - 2 ) ); }

  void fill( const T &value )
  {
    if constexpr ( kInline ) {
      std::fill_n( data_.begin(), size(), value );
    } else {
      std::fill_n( data_.get(), size(), value );
    }
  }

private:
  Container data_;
  Eigen::Index rows_ = 0;
  Eigen::Index cols_ = 0;

  template<typename U, int, int>
  friend class EdgeGrid2D;
};
} // namespace map_bag

#endif // MAP_BAG_EDGE_GRID_2D_HPP
