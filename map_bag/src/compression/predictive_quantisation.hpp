//
// Created by Stefan Fabian on 19.02.26.
//

#ifndef MAP_BAG_COMPRESSION_PREDICTIVE_QUANTISATION_HPP
#define MAP_BAG_COMPRESSION_PREDICTIVE_QUANTISATION_HPP

#include "map_bag/compression/layer_compressor.hpp"
#include <hector_math/types/eigen.h>

namespace map_bag::compression
{

CompressedLayer compressPredictiveQuantisation( Eigen::Ref<const hector_math::GridMapf> grid,
                                                const CompressionConfig &config );

hector_math::GridMapf decompressPredictiveQuantisation( const CompressedLayer &compressed );

} // namespace map_bag::compression

#endif // MAP_BAG_COMPRESSION_PREDICTIVE_QUANTISATION_HPP
