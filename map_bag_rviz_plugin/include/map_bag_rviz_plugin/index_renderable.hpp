//
// Created by stefan on 05.06.24.
//

#ifndef INDEX_RENDERABLE_HPP
#define INDEX_RENDERABLE_HPP

#include <OgreSimpleRenderable.h>

namespace map_bag_rviz_plugin
{
class IndexRenderable : public Ogre::SimpleRenderable
{
public:
  IndexRenderable( Ogre::VertexData *vertex_data, Ogre::RenderOperation::OperationType operation );
  ~IndexRenderable() override;

  Ogre::Real getBoundingRadius() const override;

  Ogre::Real getSquaredViewDepth( const Ogre::Camera *cam ) const override;

  Ogre::HardwareBufferLockGuard beginUpdate( size_t index_count );

  void finishUpdate( size_t index_count, const Ogre::AxisAlignedBox &m_box );

protected:
  std::unique_ptr<Ogre::IndexData> index_data_;
  /// Maximum capacity of the currently allocated index buffer.
  size_t index_buffer_capacity_ = 0;
};
} // namespace map_bag_rviz_plugin

#endif // INDEX_RENDERABLE_HPP
