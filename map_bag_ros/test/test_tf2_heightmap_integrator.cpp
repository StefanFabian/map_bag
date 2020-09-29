#include <map_bag_ros/integrators/tf2_heightmap_integrator.hpp>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

using namespace map_bag;
using namespace hector_math;

TEST( Tf2HeightmapIntegrator, integrate )
{
  auto node = std::make_shared<rclcpp::Node>( "test_tf2_heightmap_integrator" );
  tf2_ros::StaticTransformBroadcaster broadcaster( node );
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "sensor";
  transform.transform.translation.x = 2;
  transform.transform.translation.y = 3;
  transform.transform.translation.z = 0.5;
  broadcaster.sendTransform( transform );

  auto map_bag = std::make_shared<MapBag>( 1.0, "map" );
  map_bag_ros::integrators::Tf2HeightmapIntegrator integrator( node, map_bag );
  GridMapf elevation = GridMapf::Constant( 4, 4, 1 );
  elevation( 0, 0 ) = UnknownValue;
  auto heightmap = std::make_shared<Heightmap>( elevation, 1.0, Vector2d( 1, 1 ), "sensor" );
  // Heightmaps are dropped until the transform is received
  for ( int i = 0; i < 500 && map_bag->empty(); ++i ) {
    integrator.integrate( heightmap );
    std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
  }
  ASSERT_EQ( map_bag->size(), 1U );
  const auto map = map_bag->begin()->second;
  EXPECT_TRUE( map->origin2D().isApprox( Vector2d( 3, 4 ) ) ) << map->origin2D().transpose();
  EXPECT_TRUE( IsUnknownValue( map->elevation()( 0, 0 ) ) );
  EXPECT_FLOAT_EQ( map->elevation()( 1, 1 ), 1.5f );
}

TEST( Tf2HeightmapIntegrator, heightmapWithoutFrameIsNotTranslated )
{
  auto node = std::make_shared<rclcpp::Node>( "test_tf2_heightmap_integrator" );
  auto map_bag = std::make_shared<MapBag>( 1.0, "map" );
  map_bag_ros::integrators::Tf2HeightmapIntegrator integrator( node, map_bag );
  integrator.integrate(
      std::make_shared<Heightmap>( GridMapf::Constant( 4, 4, 1 ), 1.0, Vector2d( 1, 1 ), "" ) );
  ASSERT_EQ( map_bag->size(), 1U );
  const auto map = map_bag->begin()->second;
  EXPECT_TRUE( map->origin2D().isApprox( Vector2d( 1, 1 ) ) ) << map->origin2D().transpose();
  EXPECT_FLOAT_EQ( map->elevation()( 1, 1 ), 1.0f );
}

int main( int argc, char **argv )
{
  rclcpp::init( argc, argv );
  testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
