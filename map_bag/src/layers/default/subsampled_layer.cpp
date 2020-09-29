//
// Created by Stefan Fabian on 24.02.26.
//

#include "map_bag/layers/default/subsampled_layer.hpp"
#include "map_bag/_internal/exceptions.hpp"
#include "map_bag/map.hpp"

#include <algorithm>
#include <vector>

namespace map_bag
{

template<SubsamplingFilter F>
SubsampledMapLayer<F>::SubsampledMapLayer( const Map *map, std::string name, std::string source_layer,
                                           int resolution_factor, float initial_value )
    : DerivedMapLayer( std::move( name ), map, initial_value, { source_layer }, resolution_factor ),
      source_layer_( std::move( source_layer ) ), resolution_factor_( resolution_factor )
{
}

template<SubsamplingFilter F>
float SubsampledMapLayer<F>::applyFilter( const hector_math::GridMapf &source,
                                          Eigen::Index base_row, Eigen::Index base_col,
                                          Eigen::Index src_rows, Eigen::Index src_cols ) const
{
  const int rf = resolution_factor_;
  const Eigen::Index row_end = std::min( base_row + rf, src_rows );
  const Eigen::Index col_end = std::min( base_col + rf, src_cols );

  if constexpr ( F == SubsamplingFilter::Min ) {
    float result = std::numeric_limits<float>::max();
    for ( Eigen::Index r = base_row; r < row_end; ++r ) {
      for ( Eigen::Index c = base_col; c < col_end; ++c ) {
        float val = source( r, c );
        if ( IsUnknownValue( val ) )
          continue;
        result = std::min( result, val );
      }
    }
    return result == std::numeric_limits<float>::max() ? UnknownValue : result;
  } else if constexpr ( F == SubsamplingFilter::Max ) {
    float result = std::numeric_limits<float>::lowest();
    for ( Eigen::Index r = base_row; r < row_end; ++r ) {
      for ( Eigen::Index c = base_col; c < col_end; ++c ) {
        float val = source( r, c );
        if ( IsUnknownValue( val ) )
          continue;
        result = std::max( result, val );
      }
    }
    return result == std::numeric_limits<float>::lowest() ? UnknownValue : result;
  } else if constexpr ( F == SubsamplingFilter::Average ) {
    float sum = 0;
    int count = 0;
    for ( Eigen::Index r = base_row; r < row_end; ++r ) {
      for ( Eigen::Index c = base_col; c < col_end; ++c ) {
        float val = source( r, c );
        if ( IsUnknownValue( val ) )
          continue;
        sum += val;
        ++count;
      }
    }
    return count > 0 ? sum / static_cast<float>( count ) : UnknownValue;
  } else if constexpr ( F == SubsamplingFilter::Median ) {
    // Note: For even-count cells, returns the upper median (element at size/2).
    std::vector<float> values;
    values.reserve( static_cast<size_t>( rf * rf ) );
    for ( Eigen::Index r = base_row; r < row_end; ++r ) {
      for ( Eigen::Index c = base_col; c < col_end; ++c ) {
        float val = source( r, c );
        if ( IsUnknownValue( val ) )
          continue;
        values.push_back( val );
      }
    }
    if ( values.empty() )
      return UnknownValue;
    auto mid = values.begin() + static_cast<std::ptrdiff_t>( values.size() / 2 );
    std::nth_element( values.begin(), mid, values.end() );
    return *mid;
  }
}

template<SubsamplingFilter F>
hector_math::BlockIndices SubsampledMapLayer<F>::update( const hector_math::BlockIndices &block )
{
  const MapLayer::SharedPtr &source = map()->getLayer( source_layer_ );
  const auto &source_data = source->data();
  auto &result = backbuffer();

  const Eigen::Index src_rows = source_data.rows();
  const Eigen::Index src_cols = source_data.cols();
  const int rf = resolution_factor_;

  // The block is in this layer's coordinate space (lower resolution)
  Eigen::Index x0 = std::max<Eigen::Index>( block.x0, 0 );
  Eigen::Index y0 = std::max<Eigen::Index>( block.y0, 0 );
  Eigen::Index xend = std::min<Eigen::Index>( block.x0 + block.rows, result.rows() );
  Eigen::Index yend = std::min<Eigen::Index>( block.y0 + block.cols, result.cols() );

  for ( Eigen::Index col = y0; col < yend; ++col ) {
    for ( Eigen::Index row = x0; row < xend; ++row ) {
      Eigen::Index base_row = row * rf;
      Eigen::Index base_col = col * rf;
      result( row, col ) = applyFilter( source_data, base_row, base_col, src_rows, src_cols );
    }
  }

  return { x0, y0, xend - x0, yend - y0 };
}

// Explicit template instantiations
template class SubsampledMapLayer<SubsamplingFilter::Min>;
template class SubsampledMapLayer<SubsamplingFilter::Max>;
template class SubsampledMapLayer<SubsamplingFilter::Average>;
template class SubsampledMapLayer<SubsamplingFilter::Median>;

SubsampledMapBagLayer::SubsampledMapBagLayer( std::string source_layer, int resolution_factor,
                                              SubsamplingFilter filter, std::string name,
                                              float initial_value )
    : DerivedMapBagLayer( name.empty() ? source_layer + "_" + std::to_string( resolution_factor )
                                       : std::move( name ) ),
      source_layer_( std::move( source_layer ) ), resolution_factor_( resolution_factor ),
      filter_( filter ), initial_value_( initial_value )
{
}

LayerBase::SharedPtr SubsampledMapBagLayer::createLayer( const std::shared_ptr<const Map> &map )
{
  switch ( filter_ ) {
  case SubsamplingFilter::Min:
    return std::make_shared<SubsampledMapLayer<SubsamplingFilter::Min>>(
        map.get(), name(), source_layer_, resolution_factor_, initial_value_ );
  case SubsamplingFilter::Max:
    return std::make_shared<SubsampledMapLayer<SubsamplingFilter::Max>>(
        map.get(), name(), source_layer_, resolution_factor_, initial_value_ );
  case SubsamplingFilter::Average:
    return std::make_shared<SubsampledMapLayer<SubsamplingFilter::Average>>(
        map.get(), name(), source_layer_, resolution_factor_, initial_value_ );
  case SubsamplingFilter::Median:
    return std::make_shared<SubsampledMapLayer<SubsamplingFilter::Median>>(
        map.get(), name(), source_layer_, resolution_factor_, initial_value_ );
  default:
    throw map_bag::MapBagException( "Unknown subsampling filter type: " +
                                    std::to_string( static_cast<int>( filter_ ) ) );
    return nullptr; // Unreachable
  }
}

} // namespace map_bag
