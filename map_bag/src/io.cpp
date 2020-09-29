#include "map_bag/io.hpp"
#include "map_bag/edit/map_bag_writer.hpp"
#include <hector_math/helpers/eigen.h>

#include <Eigen/Geometry>

namespace map_bag
{
namespace io
{

namespace impl
{
const uint16_t MAP_VERSION = 3;
const uint16_t MAP_MIN_COMPATIBLE_VERSION = 2;

template<typename T>
void writeToStream( std::ostream &stream, const T &val, unsigned int times = 1 )
{
  constexpr size_t size = sizeof( T );
  for ( unsigned int i = 0; i < times; ++i )
    stream.write( reinterpret_cast<const char *>( &val ), size );
}

template<typename T>
void writeArrayToStream( std::ostream &stream, const T *data, unsigned int length )
{
  stream.write( reinterpret_cast<const char *>( data ), length * sizeof( T ) );
}

template<typename T>
bool readFromStream( std::istream &stream, T &val )
{
  constexpr size_t count = sizeof( T );
  char bytes[count];
  stream.read( bytes, count );
  val = *reinterpret_cast<T *>( bytes );
  return !stream.fail();
}

/*!
 * Tries to find the given keyword in the stream. If found returns true and leaves the stream at the
 * position right after the keyword.
 * @param stream The input stream where the keyword is searched.
 * @param keyword The keyword that is looked for
 * @return True if keyword was found, false if end of stream was reached.
 */
bool findKeyword( std::istream &stream, const std::string &keyword )
{
  size_t index = 0;
  size_t length = keyword.length();
  char val;
  while ( !stream.eof() ) {
    stream.get( val );
    if ( val == keyword[index] ) {
      ++index;
      if ( index == length )
        return true;
    } else {
      index = 0;
    }
  }
  return false;
}

template<typename ScalarType>
Eigen::Array<ScalarType, -1, -1> gridMapFromBuffer( float *buffer, Eigen::Index rows,
                                                    Eigen::Index cols )
{
  return Eigen::Map<Eigen::Array<float, -1, -1>>( buffer, rows, cols ).cast<ScalarType>().eval();
}

template<>
Eigen::Array<float, -1, -1> gridMapFromBuffer<float>( float *buffer, Eigen::Index rows,
                                                      Eigen::Index cols )
{
  return Eigen::Map<Eigen::Array<float, -1, -1>>( buffer, rows, cols );
}

template<typename Type>
bool validPosition( const hector_math::Vector3<Type> &pos )
{
  return std::isfinite( pos.x() ) && std::isfinite( pos.y() );
  ; // && std::isfinite( pos.z());
}

template<typename Type>
bool validOrientation( const Eigen::Quaternion<Type> &q )
{
  return std::isfinite( q.w() ) && std::isfinite( q.x() ) && std::isfinite( q.y() ) &&
         std::isfinite( q.z() );
}
} // namespace impl

/*!
 * Format of a MapBag binary file (.mapbag) version 3:
 * -  3 BYTES Binary encoded "WHM"
 * -  1 BYTE RESERVED
 * -  2 BYTE VERSION
 * -  2 BYTE MINIMUM VERSION
 * - 24 BYTES RESERVED
 * -  4 BYTES Resolution (float)
 * -  4 BYTES Merge distance (float) - OUTDATED
 * -  4 BYTES Max submap size (int) - OUTDATED
 * -  4 BYTES Min Map Growth (int) - OUTDATED
 * -  4 BYTES Min Map Overlap (int) - OUTDATED
 * -  4 BYTES Branch Z Difference (float) - OUTDATED
 * - 38 BYTES RESERVED
 * -  2 BYTES Length of elevation frame string (unsigned short)
 * -    ASCII encoded elevation frame string
 * -  X Map Frames
 *
 * Map Frame:
 * -  4 BYTES Binary encoded "HMAP"
 * -  4 BYTES Position X as float
 * -  4 BYTES Position Y as float
 * -  4 BYTES Position Z as float
 * -  4 BYTES ONE (float)
 * - 12 BYTES ZERO (float)
 * -  4 BYTES Plane Alpha
 * -  4 BYTES Plane Beta
 * - 24 BYTES RESERVED
 * -  4 BYTES Row count as unsigned int32
 * -  4 BYTES Column count as unsigned int32
 * -  Row count * Column count * 4 BYTES elevation content as float stored in column major
 *
 */
void writeToStream( const MapBag &bag, std::ostream &output )
{
  using namespace impl;
  // TODO Verify endianness
  output.write( "WHM", 3 );
  writeToStream<uint8_t>( output, 0, 1 );                        // RESERVED
  writeToStream<uint16_t>( output, MAP_VERSION );                // VERSION
  writeToStream<uint16_t>( output, MAP_MIN_COMPATIBLE_VERSION ); // MIN VERSION
  writeToStream<uint8_t>( output, 0, 24 );                       // RESERVED
  writeToStream<float>( output, bag.resolution() );
  writeToStream<float>( output, 2.0 );
  writeToStream<int32_t>( output, 400 );
  writeToStream<int32_t>( output, 20 );
  writeToStream<int32_t>( output, 20 );
  writeToStream<float>( output, 0.3f );
  writeToStream<uint8_t>( output, 0, 38 ); // RESERVED
  writeToStream<uint16_t>( output, bag.frame().length() );
  output.write( bag.frame().c_str(), bag.frame().length() );

  for ( const auto &[_, entry] : bag ) {
    output.write( "HMAP", 4 );
    writeToStream<float>( output, entry->origin().x() );
    writeToStream<float>( output, entry->origin().y() );
    writeToStream<float>( output, entry->origin().z() );
    writeToStream<float>( output, 1 );
    writeToStream<float>( output, 0, 3 );
    writeToStream<float>( output, entry->gradientX() );
    writeToStream<float>( output, entry->gradientY() );
    writeToStream<uint8_t>( output, 0, 24 ); // RESERVED
    const hector_math::GridMap<float> &map = entry->elevation();
    size_t rows = map.rows();
    size_t cols = map.cols();
    writeToStream<uint32_t>( output, rows );
    writeToStream<uint32_t>( output, cols );
    writeArrayToStream<float>( output, map.template cast<float>().eval().data(), rows * cols );
  }
}

MapBag::SharedPtr loadFromStream( std::istream &input )
{
  using namespace impl;
  std::string identifier;
  identifier.resize( 3 );
  input.read( identifier.data(), 3 );
  if ( identifier != "WHM" )
    throw std::ios_base::failure( "Invalid file format!" );

  input.ignore( 1 ); // RESERVED
  uint16_t version;
  if ( !readFromStream( input, version ) )
    throw std::ios_base::failure( "Failed to load version!" );
  uint16_t min_version;
  if ( !readFromStream( input, min_version ) )
    throw std::ios_base::failure( "Failed to load min version!" );
  if ( min_version > MAP_VERSION )
    throw std::ios_base::failure( "Map is too new for this version of the MapBag library!" );

  if ( version >= 2 ) {
    input.ignore( 24 ); // RESERVED
  } else {
    input.ignore( 8 ); // RESERVED
  }
  float resolution;
  if ( !readFromStream( input, resolution ) )
    throw std::ios_base::failure( "Failed to load resolution_!" );
  float merge_distance;
  if ( !readFromStream( input, merge_distance ) )
    throw std::ios_base::failure( "Failed to load merge distance!" );
  if ( version >= 2 ) {
    input.ignore( 16 ); // Ignore outdated fields
    input.ignore( 38 ); // RESERVED
  } else {
    input.ignore( 14 ); // RESERVED
  }
  uint16_t frame_length;
  if ( !readFromStream( input, frame_length ) )
    throw std::ios_base::failure( "Failed to load frame length." );
  std::string map_frame;
  map_frame.resize( frame_length );
  input.read( map_frame.data(), frame_length );
  if ( input.fail() )
    throw std::ios_base::failure( "Failed to read elevation frame." );
  MapBag::SharedPtr result = std::make_shared<MapBag>( resolution, map_frame );
  MapBagWriter::UniquePtr writer = result->lockForWrite();
  while ( input.good() ) {
    std::string map_keyword;
    map_keyword.resize( 4 );
    input.read( map_keyword.data(), 4 );
    if ( input.fail() && input.eof() ) {
      break;
    }
    if ( map_keyword != "HMAP" )
      throw std::ios_base::failure( "Corrupted submap while loading map bag! Invalid keyword." );

    // x,y,z,w,x,y,,z,rows,cols,mat in col major
    float gradient_x;
    float gradient_y;
    hector_math::Vector3<float> position;
    if ( !readFromStream( input, position.x() ) || !readFromStream( input, position.y() ) ||
         !readFromStream( input, position.z() ) || !validPosition( position ) ) {
      throw std::ios_base::failure( "Corrupted submap while loading map bag!"
                                    "Could not load position or position was invalid." );
    }

    if ( version >= 3 ) {
      Eigen::Quaternion<float> q;
      if ( !readFromStream( input, q.w() ) || q.w() != 1.0f || !readFromStream( input, q.x() ) ||
           q.x() != 0.0f || !readFromStream( input, q.y() ) || q.y() != 0.0f ||
           !readFromStream( input, q.z() ) || q.z() != 0.0f ) {
        throw std::ios_base::failure(
            "Corrupted submap while loading map bag!"
            "Map orientation is not a supported parameter for this version anymore." );
      }
    } else {
      Eigen::Quaternion<float> q;
      if ( !readFromStream( input, q.w() ) || !readFromStream( input, q.x() ) ||
           !readFromStream( input, q.y() ) || !readFromStream( input, q.z() ) ||
           !validOrientation( q ) ) {
        throw std::ios_base::failure( "Corrupted submap while loading map bag!"
                                      "Could not load orientation or orientation was invalid." );
      }
    }
    if ( version >= 2 ) {
      if ( !readFromStream( input, gradient_x ) || !readFromStream( input, gradient_y ) ||
           !std::isfinite( gradient_x ) || !std::isfinite( gradient_y ) ) {
        throw std::ios_base::failure( "Corrupted submap while loading map bag!"
                                      "Could not load plane orientation or it was invalid." );
      }
      input.ignore( 24 ); // RESERVED
    } else {
      gradient_x = 0;
      gradient_y = 0;
    }
    uint32_t rows, cols;
    if ( !readFromStream( input, rows ) || !readFromStream( input, cols ) ) {
      throw std::ios_base::failure( "Corrupted submap while loading map bag!"
                                    "Could not load row or column count." );
    }
    if ( rows > 16'384 || cols > 16'384 ) {
      throw std::ios_base::failure( "Corrupted submap while loading map bag!"
                                    "Row or column count is too large." );
    }
    size_t count = static_cast<size_t>( rows ) * cols;
    std::vector<float> buffer( count );
    input.read( static_cast<char *>( static_cast<void *>( buffer.data() ) ), count * sizeof( float ) );
    if ( input.fail() )
      throw std::ios_base::failure( "Corrupted submap while loading map bag!"
                                    "Could not load elevation data." );
    hector_math::GridMap<float> gridmap = gridMapFromBuffer<float>( buffer.data(), rows, cols );
    auto map =
        std::make_shared<Map>( gridmap, position.cast<double>(), (double)resolution,
                               std::string( map_frame ), (double)gradient_x, (double)gradient_y );
    writer->addMap( map );
  }
  return result;
}
} // namespace io
} // namespace map_bag
