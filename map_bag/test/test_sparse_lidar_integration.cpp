#include <gtest/gtest.h>
#include <map_bag/integrators/sensor.hpp>
#include <map_bag/integrators/wavefront/integration/sparse_lidar_integration.hpp>

using namespace hector_math;
using namespace map_bag;
using namespace map_bag::integrators;
using namespace map_bag::integrators::wavefront;

namespace
{
constexpr double kResolution = 0.05;
constexpr Eigen::Index kCells = 20;

//! A flat map patch centred at (1.5, 0) whose cells all hold ``height`` with a tiny variance,
//! i.e. a surface the integrator is very confident about.
MapPatch confidentPatch( float height )
{
  MapPatch patch;
  patch.origin = Vector3d( 1.5, 0.0, 0.0 );
  patch.cells = Grid2D<Patch::Cell>( kCells, kCells );
  patch.clearing_cells = Grid2D<MapPatch::ClearingCell>( kCells, kCells );
  for ( Eigen::Index row = 0; row < kCells; ++row ) {
    for ( Eigen::Index col = 0; col < kCells; ++col ) {
      patch.cells( row, col ).ground = { height, 1e-6f };
    }
  }
  patch.min = patch.max = height;
  patch.initClearingCells();
  return patch;
}

Sensor lidarAbove()
{
  Sensor sensor;
  sensor.type = SensorType::LIDAR;
  sensor.pose = Posed::Identity();
  sensor.pose.translation() = Vector3d( 0.0, 0.0, 0.27 );
  // Updates are gated on the stored cell height being inside the FOV; the ground 1.5 m ahead
  // of a sensor 0.27 m up sits 10 deg below the horizon, so use a band like a downward tilted lidar.
  sensor.vertical_fov_min = -30.0f * M_PI / 180.0f;
  sensor.updateFovSolidAngle();
  return sensor;
}

//! Integrates ``scans`` scans that each hit the patch centre at ``z`` and returns the ground value
//! of the hit cell after every scan.
std::vector<float> integrateHits( MapPatch &patch, const Sensor &sensor, float z, int scans )
{
  WavefrontIntegratorSettings settings;
  const Vector3f point( 1.5f, 0.0f, z );
  Eigen::Index row = -1, col = -1;
  std::vector<float> values;
  for ( int i = 0; i < scans; ++i ) {
    EXPECT_TRUE( sparse_lidar_integration::collectInMapPatch( patch, point, sensor, kResolution ) );
    if ( row < 0 ) {
      for ( Eigen::Index r = 0; r < kCells && row < 0; ++r )
        for ( Eigen::Index c = 0; c < kCells && row < 0; ++c )
          if ( IsKnownValue( patch.cells( r, c ).scan.value ) ) {
            row = r;
            col = c;
          }
    }
    sparse_lidar_integration::integrateScanInMapPatch( patch, sensor, kResolution, settings );
    values.push_back( patch.cells( row, col ).ground.value );
  }
  return values;
}
} // namespace

// A confidently mapped obstacle that disappears: ground hits accumulate clearing evidence and the
// cell must end up at the ground height the hits reported, not stay near the old obstacle height.
TEST( SparseLidarIntegration, ClearedCellTakesTheHeightOfTheContradictingMeasurements )
{
  MapPatch patch = confidentPatch( 0.15f );
  const Sensor sensor = lidarAbove();
  const std::vector<float> values = integrateHits( patch, sensor, 0.0f, 40 );
  EXPECT_NEAR( values.back(), 0.0f, 0.01f );
  // Clearing needs several hits before the evidence threshold is reached, but must not take
  // dozens of scans at 1.5 m.
  const auto cleared =
      std::find_if( values.begin(), values.end(), []( float v ) { return std::abs( v ) < 0.01f; } );
  EXPECT_LT( std::distance( values.begin(), cleared ), 20 );
}

// A surface that rises where confident ground was mapped enters through the same evidence path
// when a single measurement is too uncertain to replace the cell outright (the default noise
// model assumes SLAM poses); the cell must end up at the new height.
TEST( SparseLidarIntegration, RaisedSurfaceEntersThroughEvidence )
{
  MapPatch patch = confidentPatch( 0.0f );
  const Sensor sensor = lidarAbove();
  const std::vector<float> values = integrateHits( patch, sensor, 0.15f, 40 );
  EXPECT_NEAR( values.back(), 0.15f, 0.01f );
}
