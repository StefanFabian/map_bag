//
// Created by stefan on 31.01.25.
//
#include "map_bag_ros/message_conversions/point_cloud.hpp"
#include <rclcpp/time.hpp>

namespace map_bag_ros::message_conversions
{

template<typename T>
void copyDataFromMsg( Eigen::Matrix3Xf &out, const unsigned char *data, unsigned int width,
                      unsigned int height, unsigned int row_step, unsigned int point_step,
                      unsigned int x_offset, unsigned int y_offset, unsigned int z_offset )
{
  for ( unsigned int i = 0; i < height; ++i ) {
    const unsigned char *row_data = data;
    for ( unsigned int k = 0; k < width; ++k ) {
      out.col( i * width + k ).x() =
          static_cast<float>( *reinterpret_cast<const T *>( row_data + x_offset ) );
      out.col( i * width + k ).y() =
          static_cast<float>( *reinterpret_cast<const T *>( row_data + y_offset ) );
      out.col( i * width + k ).z() =
          static_cast<float>( *reinterpret_cast<const T *>( row_data + z_offset ) );
      row_data += point_step;
    }
    data += row_step;
  }
}

map_bag::PointCloud msgToPointCloud( const sensor_msgs::msg::PointCloud2 &msg )
{
  using namespace std::chrono;
  map_bag::PointCloud cloud;
  cloud.header.stamp =
      system_clock::time_point( nanoseconds( rclcpp::Time( msg.header.stamp ).nanoseconds() ) );
  cloud.header.frame = msg.header.frame_id;
  cloud.valid.resize( msg.width * msg.height );
  cloud.valid.fill( true );
  cloud.xyz.resize( 3, msg.width * msg.height );
  sensor_msgs::msg::PointField x_field;
  sensor_msgs::msg::PointField y_field;
  sensor_msgs::msg::PointField z_field;
  for ( const auto &field : msg.fields ) {
    if ( field.name == "x" ) {
      x_field = field;
    } else if ( field.name == "y" ) {
      y_field = field;
    } else if ( field.name == "z" ) {
      z_field = field;
    }
  }
  if ( x_field.datatype != y_field.datatype || x_field.datatype != z_field.datatype ) {
    throw std::runtime_error( "Different data types for x, y, z fields are not supported." );
  }

  switch ( x_field.datatype ) {
  case sensor_msgs::msg::PointField::INT8:
    copyDataFromMsg<int8_t>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                             msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::UINT8:
    copyDataFromMsg<uint8_t>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                              msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::INT16:
    copyDataFromMsg<int16_t>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                              msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::UINT16:
    copyDataFromMsg<uint16_t>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                               msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::INT32:
    copyDataFromMsg<int32_t>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                              msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::UINT32:
    copyDataFromMsg<uint32_t>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                               msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::FLOAT32:
    copyDataFromMsg<float>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                            msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  case sensor_msgs::msg::PointField::FLOAT64:
    copyDataFromMsg<double>( cloud.xyz, msg.data.data(), msg.width, msg.height, msg.row_step,
                             msg.point_step, x_field.offset, y_field.offset, z_field.offset );
    break;
  default:
    throw std::runtime_error( "Unsupported data type " + std::to_string( x_field.datatype ) +
                              " for x, y, z fields." );
  }

  return cloud;
}

namespace
{
sensor_msgs::msg::PointField createField( const std::string &name, size_t offset, uint8_t datatype,
                                          size_t count )
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = count;
  return field;
}
} // namespace

sensor_msgs::msg::PointCloud2 pointCloudToMsg( const map_bag::PointCloud &cloud, bool include_normals )
{
  if ( cloud.normal.size() != cloud.xyz.size() ) {
    include_normals = false;
  }

  using namespace std::chrono;
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp =
      rclcpp::Time( duration_cast<nanoseconds>( cloud.header.stamp.time_since_epoch() ).count() );
  msg.header.frame_id = cloud.header.frame;
  msg.height = 1;
  msg.fields.resize( 3 );
  msg.fields[0] = createField( "x", 0, sensor_msgs::msg::PointField::FLOAT32, 1 );
  msg.fields[1] = createField( "y", 4, sensor_msgs::msg::PointField::FLOAT32, 1 );
  msg.fields[2] = createField( "z", 8, sensor_msgs::msg::PointField::FLOAT32, 1 );
  if ( include_normals ) {
    msg.fields.resize( 6 );
    msg.fields[3] = createField( "normal_x", 12, sensor_msgs::msg::PointField::FLOAT32, 1 );
    msg.fields[4] = createField( "normal_y", 16, sensor_msgs::msg::PointField::FLOAT32, 1 );
    msg.fields[5] = createField( "normal_z", 20, sensor_msgs::msg::PointField::FLOAT32, 1 );
  }
  msg.is_bigendian = false;
  msg.point_step = ( include_normals ? 6 : 3 ) * sizeof( float );
  msg.data.resize( msg.point_step * cloud.xyz.cols() );
  float *data = reinterpret_cast<float *>( msg.data.data() );
  int count = 0;
  for ( Eigen::Index col = 0; col < cloud.xyz.cols(); ++col ) {
    if ( cloud.valid.size() > col && !cloud.valid( col ) )
      continue;
    *data++ = cloud.xyz( 0, col );
    *data++ = cloud.xyz( 1, col );
    *data++ = cloud.xyz( 2, col );
    if ( include_normals ) {
      *data++ = cloud.normal( 0, col );
      *data++ = cloud.normal( 1, col );
      *data++ = cloud.normal( 2, col );
    }
    count++;
  }
  msg.data.resize( count * msg.point_step );
  msg.width = count;
  msg.row_step = msg.point_step * msg.width;
  msg.is_dense = true;
  return msg;
}
} // namespace map_bag_ros::message_conversions
