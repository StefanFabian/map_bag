//
// Created by stefan on 05.06.24.
//
#include "map_bag_rviz_plugin/index_renderable.hpp"
#include <OgreCamera.h>
#include <OgreHardwareBufferManager.h>

#include "helpers.hpp"

using namespace Ogre;

namespace map_bag_rviz_plugin
{
IndexRenderable::IndexRenderable( VertexData *vertex_data, RenderOperation::OperationType operation )
{
  mRenderOp.operationType = operation;
  mRenderOp.useIndexes = true;
  mRenderOp.vertexData = vertex_data;
  index_data_ = std::make_unique<IndexData>();
  mRenderOp.indexData = index_data_.get();
  mRenderOp.indexData->indexStart = 0;
}

IndexRenderable::~IndexRenderable() { mRenderOp.indexData = nullptr; }

Real IndexRenderable::getBoundingRadius() const
{
  return ( mBox.getMaximum() - mBox.getMinimum() ).length();
}

Real IndexRenderable::getSquaredViewDepth( const Camera *cam ) const
{
  const Vector3 vMin = mBox.getMinimum();
  const Vector3 vMax = mBox.getMaximum();
  const Vector3 vMid = ( ( vMax - vMin ) * 0.5 ) + vMin;
  const Vector3 vDist = cam->getDerivedPosition() - vMid;

  return vDist.squaredLength();
}

Ogre::HardwareBufferLockGuard IndexRenderable::beginUpdate( size_t index_count )
{
  if ( const size_t new_index_capacity = bit_ceil( index_count );
       new_index_capacity != index_buffer_capacity_ ) {
    index_buffer_capacity_ = new_index_capacity;
    mRenderOp.indexData->indexBuffer = HardwareBufferManager::getSingleton().createIndexBuffer(
        HardwareIndexBuffer::IT_32BIT, index_buffer_capacity_,
        HardwareBuffer::HBU_DYNAMIC_WRITE_ONLY );
  }

  HardwareBufferLockGuard ibuf_lock( mRenderOp.indexData->indexBuffer, HardwareBuffer::HBL_DISCARD );
  return ibuf_lock;
}

void IndexRenderable::finishUpdate( size_t index_count, const AxisAlignedBox &m_box )
{
  mRenderOp.indexData->indexStart = 0;
  mRenderOp.indexData->indexCount = index_count;
  mBox = m_box;
}
} // namespace map_bag_rviz_plugin
