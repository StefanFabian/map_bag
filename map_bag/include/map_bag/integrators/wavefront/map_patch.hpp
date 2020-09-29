#ifndef MAP_BAG_INTEGRATORS_WAVEFRONT_MAP_PATCH_HPP
#define MAP_BAG_INTEGRATORS_WAVEFRONT_MAP_PATCH_HPP

#include "map_bag/integrators/wavefront/wavefront_patch.hpp"

namespace map_bag::integrators::wavefront
{

enum class ConnectionType : uint8_t { None, Weak, Strong };

class MapPatch : public WavefrontPatch
{
public:
  using SharedPtr = std::shared_ptr<MapPatch>;
  using ConstSharedPtr = std::shared_ptr<const MapPatch>;

  MapPatch() = default;

  // A copied patch is placed into a (possibly different) map whose layers do not yet contain it,
  // so it must be written on the next updateMaps() regardless of the source's state.
  explicit MapPatch( const WavefrontPatch &other ) : WavefrontPatch( other )
  {
    needs_layer_write = true;
    clearing_cells = Grid2D<ClearingCell>( cells.rows(), cells.cols() );
    initClearingCells();
  }

  //! Competing hypothesis for a cell: the fused value of the measurements that contradicted the
  //! cell since its last consistent update, and the evidence collected for it. Unknown until the
  //! first contradicting measurement.
  struct ClearingCell {
    Measurement replacement;
    double expected_number_of_hits = 0;
  };

  Grid2D<ClearingCell> clearing_cells;
  Map::SharedPtr map;
  bool needs_layer_write = true;

  void initClearingCells()
  {
    for ( Eigen::Index row = 0; row < cells.rows(); ++row ) {
      for ( Eigen::Index col = 0; col < cells.cols(); ++col ) { clearing_cells( row, col ) = {}; }
    }
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace map_bag::integrators::wavefront

#endif // MAP_BAG_INTEGRATORS_WAVEFRONT_MAP_PATCH_HPP
