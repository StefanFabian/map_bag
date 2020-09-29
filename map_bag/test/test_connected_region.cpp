#include <gtest/gtest.h>
#include <map_bag/integrators/wavefront/candidate_manager.hpp>
#include <map_bag/integrators/wavefront/connected_region.hpp>

using namespace map_bag;
using namespace map_bag::integrators::wavefront;

namespace
{
constexpr double kResolution = 0.1;
constexpr Eigen::Index kPatchCells = 8;
constexpr Eigen::Index kCoarseCells = 2;
using Side = TraversabilityMatrix::Side;
using Connection = std::pair<int, int>;

//! All sides of a patch connect to each other, e.g. an open, flat patch.
const std::vector<Connection> kOpen = {
    { Side::Left, Side::Right }, { Side::Left, Side::Top },     { Side::Left, Side::Bottom },
    { Side::Right, Side::Top },  { Side::Right, Side::Bottom }, { Side::Top, Side::Bottom } };

//! A flat candidate patch at height z whose traversable area connects exactly the given sides.
//! known is the fraction of known cells: below 0.75 the patch cannot start a region but can still
//! be traversed into.
CandidatePatch makeCandidate( const MapIndex &index, float z,
                              const std::vector<Connection> &connections, float known = 1.0f )
{
  CandidatePatch patch;
  patch.index = index;
  const auto xy = integrators::computePatchOrigin( index.row, index.col, kPatchCells, kResolution );
  patch.origin = Eigen::Vector3d( xy.x(), xy.y(), z );
  patch.cells = Grid2D<integrators::Patch::Cell>( kPatchCells, kPatchCells );
  patch.coarse_cells = Grid2D<WavefrontPatch::CoarseCell>( kCoarseCells, kCoarseCells );
  for ( Eigen::Index col = 0; col < kCoarseCells; ++col ) {
    for ( Eigen::Index row = 0; row < kCoarseCells; ++row ) {
      auto &cell = patch.coarse_cells( row, col );
      cell.min = cell.max = z;
      cell.traversable = true;
    }
  }
  patch.min = patch.max = z;
  patch.percentage_known = known;
  patch.plane_valid = true;
  patch.ceiling_log_odds = -1.0f;
  patch.traversability.traversable_min = z;
  patch.traversability.traversable_max = z;
  for ( const auto &[from, to] : connections )
    patch.traversability.setTraversable( from, to, true );
  return patch;
}

const RegionPatch *find( const ConnectedRegion &region, const MapIndex &index )
{
  for ( const auto &region_patch : region.patches ) {
    if ( region_patch.patch->index == index )
      return &region_patch;
  }
  return nullptr;
}

CandidateManager makeManager() { return { {}, kResolution, kPatchCells }; }
} // namespace

// A row of open patches is one region and the traversal reaches both sides of the patch in the
// middle, so a neighbouring map could be connected on either side of it.
TEST( ConnectedRegion, OpenRowIsOneRegion )
{
  CandidateManager candidates = makeManager();
  candidates.addCandidate( makeCandidate( MapIndex( 0, 0 ), 0.0f, kOpen ) );
  candidates.addCandidate( makeCandidate( MapIndex( 0, 1 ), 0.0f, kOpen, 0.5f ) );
  candidates.addCandidate( makeCandidate( MapIndex( 0, 2 ), 0.0f, kOpen ) );

  const auto regions = findConnectedRegions( candidates, 1 );
  ASSERT_EQ( regions.size(), 1u );
  ASSERT_EQ( regions[0].patches.size(), 3u );
  const RegionPatch *middle = find( regions[0], MapIndex( 0, 1 ) );
  ASSERT_NE( middle, nullptr );
  EXPECT_TRUE( middle->reaches( Side::Left ) );
  EXPECT_TRUE( middle->reaches( Side::Right ) );
}

// The middle patch is only traversable from top to bottom, e.g. a wall running through it. The
// region entering it can neither continue to the patch behind it nor connect anything to the side
// it did not enter through.
TEST( ConnectedRegion, UntraversablePatchSeparatesRegions )
{
  CandidateManager candidates = makeManager();
  candidates.addCandidate( makeCandidate( MapIndex( 0, 0 ), 0.0f, kOpen ) );
  // Not a seed itself (known < 0.75), so which of its neighbours starts the region does not matter.
  candidates.addCandidate(
      makeCandidate( MapIndex( 0, 1 ), 0.0f, { { Side::Top, Side::Bottom } }, 0.5f ) );
  candidates.addCandidate( makeCandidate( MapIndex( 0, 2 ), 0.0f, kOpen ) );

  const auto regions = findConnectedRegions( candidates, 1 );
  ASSERT_EQ( regions.size(), 2u );
  for ( const auto &region : regions ) {
    const bool has_left = find( region, MapIndex( 0, 0 ) ) != nullptr;
    const bool has_right = find( region, MapIndex( 0, 2 ) ) != nullptr;
    EXPECT_FALSE( has_left && has_right ) << "The blocked patch must not connect the two sides.";
    const RegionPatch *middle = find( region, MapIndex( 0, 1 ) );
    if ( middle == nullptr )
      continue;
    // Only reached from the patch it shares the region with and it is a dead end from there.
    const int entry_side = has_left ? Side::Left : Side::Right;
    EXPECT_EQ( middle->reachable_sides, sideBit( entry_side ) );
  }
}

// A candidate the traversal only reaches through a height step it cannot cross stays out of the
// region entirely.
TEST( ConnectedRegion, DisconnectedHeightIsNotInRegion )
{
  CandidateManager candidates = makeManager();
  candidates.addCandidate( makeCandidate( MapIndex( 0, 0 ), 0.0f, kOpen ) );
  candidates.addCandidate( makeCandidate( MapIndex( 0, 1 ), 5.0f, kOpen, 0.5f ) );

  const auto regions = findConnectedRegions( candidates, 1 );
  ASSERT_EQ( regions.size(), 1u );
  ASSERT_EQ( regions[0].patches.size(), 1u );
  EXPECT_EQ( regions[0].patches[0].patch->index, MapIndex( 0, 0 ) );
}

// Regions below the minimum size are dropped, their patches are not picked up by another region.
TEST( ConnectedRegion, RegionsBelowMinSizeAreDropped )
{
  CandidateManager candidates = makeManager();
  candidates.addCandidate( makeCandidate( MapIndex( 0, 0 ), 0.0f, kOpen ) );
  candidates.addCandidate( makeCandidate( MapIndex( 0, 1 ), 0.0f, kOpen ) );
  candidates.addCandidate( makeCandidate( MapIndex( 5, 5 ), 0.0f, kOpen ) );

  const auto regions = findConnectedRegions( candidates, 2 );
  ASSERT_EQ( regions.size(), 1u );
  EXPECT_EQ( regions[0].patches.size(), 2u );
}

int main( int argc, char **argv )
{
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
