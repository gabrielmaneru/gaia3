#include "shadowMap.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/system/log.h>

#include <glad/glad.h>

ShadowView FitShadowToBox( const Vec3& lightPosition, const Vec3& lightDirection, float size, float depth, u32 mapSize )
{
	// Note: A box without width or depth can't be projected
	const float halfSize = Max( size, 0.01f ) * 0.5f;

	const Quat     lightRotation = MakeLookAtQuat( lightDirection, Vec3::V_Up );
	const Matrix44 lightView     = GetMatrix44FromScaledTransform( Inverse( ScaledTransform( lightPosition, lightRotation, Vec3::V_One ) ) );

	// Note: The view looks down -Z from the light
	const Matrix44 projection = MakeOrthographic( -halfSize, halfSize, -halfSize, halfSize, 0.0f, Max( depth, 0.01f ) );

	ShadowView shadowView;
	shadowView.viewProjection = projection * lightView;
	shadowView.texelWorldSize = 2.0f * halfSize / static_cast<float>( mapSize );
	return shadowView;
}

bool ShadowMap::Resize( u32 size )
{
	if( m_Framebuffer != 0 && GetSize() == size )
		return true;

	Destroy();

	if( !m_Depth.Create( rect{ static_cast<int>( size ), static_cast<int>( size ) }, TextureProperties::V_ShadowMap ) )
		return false;

	glGenFramebuffers( 1, &m_Framebuffer );
	glBindFramebuffer( GL_FRAMEBUFFER, m_Framebuffer );
	glFramebufferTexture2D( GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, m_Depth.GetId(), 0 );

	glDrawBuffer( GL_NONE );
	glReadBuffer( GL_NONE );

	const u32 status = glCheckFramebufferStatus( GL_FRAMEBUFFER );
	glBindFramebuffer( GL_FRAMEBUFFER, 0 );

	if( status != GL_FRAMEBUFFER_COMPLETE )
	{
		GAIA_ERROR( "ShadowMap: incomplete at {}x{}, status {:#x}", size, size, status );
		Destroy();
		return false;
	}

	return true;
}

void ShadowMap::Destroy()
{
	if( m_Framebuffer != 0 )
	{
		glDeleteFramebuffers( 1, &m_Framebuffer );
		m_Framebuffer = 0;
	}

	m_Depth.Destroy();
}

void ShadowMap::Bind() const
{
	glBindFramebuffer( GL_FRAMEBUFFER, m_Framebuffer );
}
