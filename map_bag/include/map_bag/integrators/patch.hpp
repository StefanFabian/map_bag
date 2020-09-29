//
// Created by stefan on 21.10.24.
//

#ifndef MAP_BAG_INTEGRATORS_PATCH_HPP
#define MAP_BAG_INTEGRATORS_PATCH_HPP

#include "map_bag/map.hpp"
#include "map_bag/math/grid_2d.hpp"
#include "map_bag/math/index.hpp"

namespace map_bag::integrators
{
struct Measurement {
  float value = map_bag::UnknownValue;
  float variance = map_bag::UnknownValue;
};

struct Patch {
  //! Explicitly defaulted because the virtual destructor suppresses the implicit move operations,
  //! which would silently turn every move of a patch into a deep copy of its grids.
  Patch() = default;
  Patch( const Patch & ) = default;
  Patch( Patch && ) = default;
  Patch &operator=( const Patch & ) = default;
  Patch &operator=( Patch && ) = default;
  virtual ~Patch() = default;

  using SharedPtr = std::shared_ptr<Patch>;
  using ConstSharedPtr = std::shared_ptr<const Patch>;

  // Ensure float alignment so views of the per-cell fields can be created with Eigen::Map.
  struct alignas( sizeof( float ) ) Cell {
    Measurement ground;
    // Used to temporarily store the highest scan point
    Measurement scan;
  };

  Grid2D<Cell> cells;
  Eigen::Vector3d origin;
  //! World grid index. This is not the index in the map! Used to quickly determine neighbouring patches.
  MapIndex index;
  double gradient_x = 0;
  double gradient_y = 0;

  bool isStronglyInMap( double map_plane_z, float split_threshold ) const
  {
    return std::abs( origin.z() - map_plane_z ) < split_threshold / 2.0f;
  }

  //! Computes the vertical distance between the planes of this and the other patch at the midpoint
  //! between the two patch origins.
  //! Note that this is only intended to be used for neighbouring patches.
  double planeDistanceTo( const Patch &other ) const
  {
    hector_math::Vector2d delta = ( other.origin.topRows<2>() - origin.topRows<2>() ) / 2.0;
    double z_diff =
        ( origin.z() + delta.x() * gradient_x + delta.y() * gradient_y ) -
        ( other.origin.z() - delta.x() * other.gradient_x - delta.y() * other.gradient_y );
    return z_diff;
  }

  //! The distance of point to the plane defined by the origin and the gradient.
  //! A positive distance is above the plane, a negative distance is below the plane.
  inline double planeDistanceTo( const hector_math::Vector3d &point ) const
  {
    hector_math::Vector2d delta = point.topRows<2>() - origin.topRows<2>();
    double z = origin.z() + gradient_x * delta.x() + gradient_y * delta.y();
    return point.z() - z;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

namespace detail
{
//! Stride of one cell expressed in floats. Cells are stored contiguously and column-major in
//! Grid2D, so a single member forms a column-major grid with this inner stride.
template<typename CellT>
constexpr Eigen::Index kCellFieldStride = sizeof( CellT ) / sizeof( float );

template<typename CellT>
using CellFieldStride = Eigen::Stride<Eigen::Dynamic, kCellFieldStride<CellT>>;
template<typename CellT>
using CellFieldView =
    Eigen::Map<const hector_math::GridMapf, Eigen::Unaligned, CellFieldStride<CellT>>;

//! Resolves a chain of member pointers on an object, e.g. MemberChain<&Cell::ground,
//! &Measurement::value>::get( cell ) yields cell.ground.value. A single member pointer degenerates
//! to plain member access.
template<auto... Fields>
struct MemberChain;

template<auto Field>
struct MemberChain<Field> {
  template<typename ObjT>
  static auto &get( ObjT &obj )
  {
    return obj.*Field;
  }
};

template<auto Field, auto... Rest>
struct MemberChain<Field, Rest...> {
  template<typename ObjT>
  static auto &get( ObjT &obj )
  {
    return MemberChain<Rest...>::get( obj.*Field );
  }
};

template<typename CellT, auto... Fields>
inline CellFieldView<CellT> cellFieldView( const Grid2D<CellT> &cells )
{
  static_assert( sizeof( CellT ) % sizeof( float ) == 0,
                 "Cell must be float-aligned for a strided field view" );
  assert( cells.rows() > 0 && cells.cols() > 0 );
  return CellFieldView<CellT>(
      &MemberChain<Fields...>::get( cells( 0, 0 ) ), cells.rows(), cells.cols(),
      CellFieldStride<CellT>( cells.rows() * kCellFieldStride<CellT>, kCellFieldStride<CellT> ) );
}

template<auto... Fields>
inline void loadCellField( Grid2D<Patch::Cell> &cells,
                           const Eigen::Ref<const hector_math::GridMapf> &src )
{
  assert( cells.rows() == src.rows() && cells.cols() == src.cols() );
  for ( Eigen::Index col = 0; col < cells.cols(); ++col )
    for ( Eigen::Index row = 0; row < cells.rows(); ++row )
      MemberChain<Fields...>::get( cells( row, col ) ) = src( row, col );
}
} // namespace detail

//! Zero-copy column-major view of the per-cell ground elevation as a dense Eigen array. The
//! returned map aliases `cells` and must not outlive it. Lets templated routines (e.g.
//! fitPlaneXYRobust) and Eigen block assignments read elevations without materialising a copy.
inline detail::CellFieldView<Patch::Cell> elevationView( const Grid2D<Patch::Cell> &cells )
{
  return detail::cellFieldView<Patch::Cell, &Patch::Cell::ground, &Measurement::value>( cells );
}

//! Zero-copy view of the per-cell ground variance. See elevationView.
inline detail::CellFieldView<Patch::Cell> varianceView( const Grid2D<Patch::Cell> &cells )
{
  return detail::cellFieldView<Patch::Cell, &Patch::Cell::ground, &Measurement::variance>( cells );
}

//! Owning dense copy of the per-cell elevation. Use when a routine needs to take ownership of a
//! GridMapf (e.g. the Map constructor); prefer elevationView for read-only consumers.
inline hector_math::GridMapf extractElevation( const Grid2D<Patch::Cell> &cells )
{
  return elevationView( cells );
}

//! Owning dense copy of the per-cell variance. See extractElevation.
inline hector_math::GridMapf extractVariance( const Grid2D<Patch::Cell> &cells )
{
  return varianceView( cells );
}

//! Writes a dense elevation grid into the per-cell ground value. Inverse of extractElevation.
inline void loadElevation( Grid2D<Patch::Cell> &cells,
                           const Eigen::Ref<const hector_math::GridMapf> &src )
{
  detail::loadCellField<&Patch::Cell::ground, &Measurement::value>( cells, src );
}

//! Writes a dense variance grid into the per-cell ground variance. Inverse of extractVariance.
inline void loadVariance( Grid2D<Patch::Cell> &cells,
                          const Eigen::Ref<const hector_math::GridMapf> &src )
{
  detail::loadCellField<&Patch::Cell::ground, &Measurement::variance>( cells, src );
}

/*!
 * @brief Computes the index (row, col) of the patch that contains the given point.
 * The patches are in a fixed grid based on the resolution and the patch size to allow for efficient
 * access to the patches.
 *
 * @return The index of the patch containing the point.
 */
inline MapIndex computePatchIndex( const hector_math::Vector2d &point,
                                   const Eigen::Index patch_size, const double resolution )
{
  // The cells centers should be aligned such that they are at (r/2, r/2) + i * (r, 0) + j * (0, r)
  // where r = resolution and i, j are integers.
  // Hence, if the patch size is even, the origin of the patch is at (0, 0) + i * (r, 0) + j * (0, r)
  // and if it is odd, it is at (r/2, r/2) + i * (r, 0) + j * (0, r)
  // Generally, the patch centers should be at (N/2, N/2) + i * (N, 0) + j * (0, N) where N is the
  // patch size times the resolution
  const double patch_resolution = static_cast<double>( patch_size ) * resolution;
  auto row = static_cast<Eigen::Index>( std::floor( point.x() / patch_resolution ) );
  auto col = static_cast<Eigen::Index>( std::floor( point.y() / patch_resolution ) );
  return MapIndex{ row, col };
}

/*!
 * @brief Computes the origin (center) of the patch at the given row and column.
 * @return The x- and y-coordinates of the patch origin for the patch at (row, col).
 */
inline hector_math::Vector2d computePatchOrigin( const Eigen::Index row, const Eigen::Index col,
                                                 const Eigen::Index patch_size,
                                                 const double resolution )
{
  return hector_math::Vector2d( ( row + 0.5 ) * patch_size, ( col + 0.5 ) * patch_size ) * resolution;
}

/*!
 * Computes the transform that maps a point to the patch plane coordinate system.
 * Note that this is already the transform to get the position of a point relative to the patch and
 * its plane. There is no need to invert the transform.
 */
inline hector_math::Isometry3d computePatchTransform( const Patch &patch )
{
  using hector_math::Isometry3d;
  using hector_math::Vector3d;
  Isometry3d transform = Isometry3d::Identity();
  // Using row here because we would normally use col to enter the transformation of each axis
  // and then transpose to get the inverse rotation matrix
  transform.linear().row( 0 ) = Vector3d( 1, 0, patch.gradient_x ).normalized();
  transform.linear().row( 1 ) = Vector3d( 0, 1, patch.gradient_y ).normalized();
  transform.linear().row( 2 ) = Vector3d( -patch.gradient_x, -patch.gradient_y, 1 ).normalized();
  transform.translation() = transform.linear() * ( -patch.origin );
  return transform;
}

} // namespace map_bag::integrators

#endif // MAP_BAG_INTEGRATORS_PATCH_HPP
