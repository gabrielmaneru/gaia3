#pragma once

#include <core/gfx/texture2D.h>
#include <core/math/matrix.h>

struct ShadowView
{
	Matrix44 viewProjection;

	// Note: The size of a texel in the world
	float texelWorldSize = 0.0f;
};

// Note: Casters behind the light also cast shadows, as the shadow pass clamps their depth
ShadowView FitShadowToBox( const Vec3& lightPosition, const Vec3& lightDirection, float size, float depth, u32 mapSize );

// Note: The destructor doesn't release anything. Call Destroy while the OpenGL context is alive
class ShadowMap
{
public:
	bool Resize( u32 size );
	void Destroy();

	void Bind() const;

	u32 GetDepthTexture() const { return m_Depth.GetId(); }
	u32 GetSize() const { return static_cast<u32>( m_Depth.GetSize().x ); }

private:
	u32       m_Framebuffer = 0;
	Texture2D m_Depth;
};
