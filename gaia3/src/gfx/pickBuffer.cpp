#include "pickBuffer.h"

#include <core/log.h>
#include <math/mathHelpers.h>

#include <glad/glad.h>

static_assert( sizeof( PickPixel ) == 2 * sizeof( u32 ), "PickPixel is read back as two whole numbers per pixel" );

bool PickBuffer::Resize( rect size )
{
	if( m_Framebuffer != 0 && m_Size.x == size.x && m_Size.y == size.y )
		return true;

	Destroy();

	// Note: Renderbuffers rather than textures, the pass is only ever read back, never sampled
	glGenRenderbuffers( 1, &m_IdBuffer );
	glBindRenderbuffer( GL_RENDERBUFFER, m_IdBuffer );
	glRenderbufferStorage( GL_RENDERBUFFER, GL_RG32UI, size.x, size.y );

	glGenRenderbuffers( 1, &m_DepthBuffer );
	glBindRenderbuffer( GL_RENDERBUFFER, m_DepthBuffer );
	glRenderbufferStorage( GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, size.x, size.y );
	glBindRenderbuffer( GL_RENDERBUFFER, 0 );

	glGenFramebuffers( 1, &m_Framebuffer );
	glBindFramebuffer( GL_FRAMEBUFFER, m_Framebuffer );
	glFramebufferRenderbuffer( GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, m_IdBuffer );
	glFramebufferRenderbuffer( GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, m_DepthBuffer );

	const u32 status = glCheckFramebufferStatus( GL_FRAMEBUFFER );
	glBindFramebuffer( GL_FRAMEBUFFER, 0 );

	if( status != GL_FRAMEBUFFER_COMPLETE )
	{
		GAIA_ERROR( "PickBuffer: incomplete at {}x{}, status {:#x}", size.x, size.y, status );
		Destroy();
		return false;
	}

	m_Size = size;
	return true;
}

void PickBuffer::Destroy()
{
	if( m_Framebuffer != 0 )
	{
		glDeleteFramebuffers( 1, &m_Framebuffer );
		m_Framebuffer = 0;
	}

	const u32 renderbuffers[] = { m_IdBuffer, m_DepthBuffer };
	glDeleteRenderbuffers( 2, renderbuffers );
	m_IdBuffer    = 0;
	m_DepthBuffer = 0;
	m_Size        = {};
}

void PickBuffer::BindAndClear() const
{
	glBindFramebuffer( GL_FRAMEBUFFER, m_Framebuffer );
	glViewport( 0, 0, m_Size.x, m_Size.y );

	const GLuint noObject[] = { 0, 0, 0, 0 };
	glClearBufferuiv( GL_COLOR, 0, noObject );
	glClear( GL_DEPTH_BUFFER_BIT );
}

std::vector<PickPixel> PickBuffer::Read( int x, int y, int radius, rect& outSize, int& outCenterX, int& outCenterY ) const
{
	outSize = {};
	if( m_Framebuffer == 0 )
		return {};

	// Note: OpenGL counts rows from the bottom, the mouse from the top
	const int glY    = m_Size.y - 1 - y;
	const int left   = Max( x - radius, 0 );
	const int right  = Min( x + radius, m_Size.x - 1 );
	const int bottom = Max( glY - radius, 0 );
	const int top    = Min( glY + radius, m_Size.y - 1 );
	if( left > right || bottom > top )
		return {};

	outSize = rect{ right - left + 1, top - bottom + 1 };

	std::vector<PickPixel> bottomUp( static_cast<u64>( outSize.x ) * outSize.y );
	glBindFramebuffer( GL_READ_FRAMEBUFFER, m_Framebuffer );
	glReadBuffer( GL_COLOR_ATTACHMENT0 );
	glPixelStorei( GL_PACK_ALIGNMENT, 4 );
	glReadPixels( left, bottom, outSize.x, outSize.y, GL_RG_INTEGER, GL_UNSIGNED_INT, bottomUp.data() );
	glBindFramebuffer( GL_READ_FRAMEBUFFER, 0 );

	std::vector<PickPixel> pixels( bottomUp.size() );
	for( int row = 0; row < outSize.y; ++row )
	{
		for( int column = 0; column < outSize.x; ++column )
		{
			pixels[static_cast<u64>( row ) * outSize.x + column] = bottomUp[static_cast<u64>( outSize.y - 1 - row ) * outSize.x + column];
		}
	}

	outCenterX = x - left;
	outCenterY = top - glY;
	return pixels;
}

bool PickBuffer::FindNearestHit( const std::vector<PickPixel>& pixels, rect size, int centerX, int centerY, PickPixel& outPixel )
{
	int bestDistance = -1;
	for( int row = 0; row < size.y; ++row )
	{
		for( int column = 0; column < size.x; ++column )
		{
			const PickPixel& pixel = pixels[static_cast<u64>( row ) * size.x + column];
			if( pixel.object == 0 )
				continue;

			const int distance = ( column - centerX ) * ( column - centerX ) + ( row - centerY ) * ( row - centerY );
			if( bestDistance < 0 || distance < bestDistance )
			{
				bestDistance = distance;
				outPixel     = pixel;
			}
		}
	}

	return bestDistance >= 0;
}
