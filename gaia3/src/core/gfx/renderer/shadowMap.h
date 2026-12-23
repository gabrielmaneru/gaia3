#pragma once

#include <core/gfx/texture2D.h>
#include <core/math/matrix.h>

struct ShadowView
{
	Matrix44 viewProjection;

	// Note: In world units
	float texelWorldSize = 0.0f;
};

// Note: Casters behind the light still cast, the shadow pass clamps their depth
ShadowView FitShadowToBox( const Vec3& lightPosition, const Vec3& lightDirection, float size, float depth, u32 mapSize );

// Note: Call Destroy while the OpenGL context is alive, the destructor does not release anything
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
