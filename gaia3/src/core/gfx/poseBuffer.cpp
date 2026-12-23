#include "poseBuffer.h"

#include <core/model/matrixPalette.h>

#include <glad/glad.h>

PoseBuffer& PoseBuffer::operator=( const PoseBuffer& )
{
	Clear();
	return *this;
}

PoseBuffer::~PoseBuffer()
{
	Destroy();
}

void PoseBuffer::Upload( const MatrixPalette& palette )
{
	m_MatrixCount = static_cast<u32>( palette.matrices.size() );
	if( m_MatrixCount == 0 )
		return;

	static_assert( sizeof( Matrix44 ) == 16 * sizeof( float ), "The pose buffer holds plain 4x4 float matrices" );
	if( m_Buffer == 0 )
	{
		glGenBuffers( 1, &m_Buffer );
	}
	glBindBuffer( GL_SHADER_STORAGE_BUFFER, m_Buffer );
	glBufferData( GL_SHADER_STORAGE_BUFFER, palette.matrices.size() * sizeof( Matrix44 ), palette.matrices.data(), GL_STREAM_DRAW );
	glBindBuffer( GL_SHADER_STORAGE_BUFFER, 0 );
}

void PoseBuffer::Destroy()
{
	if( m_Buffer != 0 )
	{
		glDeleteBuffers( 1, &m_Buffer );
	}
	m_Buffer      = 0;
	m_MatrixCount = 0;
}

void PoseBuffer::Bind() const
{
	if( IsEmpty() )
		return;

	// Note: Must match the pose buffer binding in the shaders
	constexpr u32 kPoseBinding = 0;
	glBindBufferBase( GL_SHADER_STORAGE_BUFFER, kPoseBinding, m_Buffer );
}
