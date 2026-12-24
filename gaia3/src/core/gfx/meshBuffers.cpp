#include "meshBuffers.h"

#include <core/model/modelDrawData.h>

#include <glad/glad.h>

#include <array>
#include <vector>

namespace
{
template <typename T>
u32 CreateAttributeBuffer( u32 attribute, const std::vector<T>& data )
{
	static_assert( sizeof( T ) % sizeof( float ) == 0, "Attribute types must only contain floats" );

	u32 buffer = 0;
	glGenBuffers( 1, &buffer );
	glBindBuffer( GL_ARRAY_BUFFER, buffer );
	glBufferData( GL_ARRAY_BUFFER, data.size() * sizeof( T ), data.data(), GL_STATIC_DRAW );

	glVertexAttribPointer( attribute, sizeof( T ) / sizeof( float ), GL_FLOAT, GL_FALSE, sizeof( T ), nullptr );
	glEnableVertexAttribArray( attribute );

	return buffer;
}

// Note: The shaders read it as a uvec4
u32 CreateIndexAttributeBuffer( u32 attribute, const std::vector<std::array<u32, 4>>& data )
{
	u32 buffer = 0;
	glGenBuffers( 1, &buffer );
	glBindBuffer( GL_ARRAY_BUFFER, buffer );
	glBufferData( GL_ARRAY_BUFFER, data.size() * sizeof( std::array<u32, 4> ), data.data(), GL_STATIC_DRAW );

	glVertexAttribIPointer( attribute, 4, GL_UNSIGNED_INT, sizeof( std::array<u32, 4> ), nullptr );
	glEnableVertexAttribArray( attribute );

	return buffer;
}
} // namespace

MeshBuffers::~MeshBuffers()
{
	Destroy();
}

void MeshBuffers::Create( const ModelDrawData& data )
{
	Destroy();

	// Note: Must match the attribute locations in the shaders
	constexpr u32 kPositionAttribute   = 0;
	constexpr u32 kNormalAttribute     = 1;
	constexpr u32 kUVAttribute         = 2;
	constexpr u32 kTangentAttribute    = 3;
	constexpr u32 kBoneIndexAttribute  = 4;
	constexpr u32 kBoneWeightAttribute = 5;

	glGenVertexArrays( 1, &m_VertexArray );
	glBindVertexArray( m_VertexArray );
	{
		m_PositionBuffer = CreateAttributeBuffer( kPositionAttribute, data.positions );
		m_NormalBuffer   = CreateAttributeBuffer( kNormalAttribute, data.normals );
		m_UVBuffer       = CreateAttributeBuffer( kUVAttribute, data.uvs );
		m_TangentBuffer  = CreateAttributeBuffer( kTangentAttribute, data.tangents );

		if( !data.boneIndices.empty() )
		{
			m_BoneIndexBuffer  = CreateIndexAttributeBuffer( kBoneIndexAttribute, data.boneIndices );
			m_BoneWeightBuffer = CreateAttributeBuffer( kBoneWeightAttribute, data.boneWeights );
		}

		glGenBuffers( 1, &m_IndexBuffer );
		glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, m_IndexBuffer );
		glBufferData( GL_ELEMENT_ARRAY_BUFFER, data.indices.size() * sizeof( u32 ), data.indices.data(), GL_STATIC_DRAW );
	}
	glBindVertexArray( 0 );
	glBindBuffer( GL_ARRAY_BUFFER, 0 );
	glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, 0 );
}

void MeshBuffers::Destroy()
{
	// Note: Empty buffers can be destroyed after the OpenGL context is gone
	if( IsEmpty() )
		return;

	const u32 buffers[] = { m_PositionBuffer, m_NormalBuffer, m_UVBuffer, m_TangentBuffer, m_IndexBuffer, m_BoneIndexBuffer, m_BoneWeightBuffer };
	glDeleteBuffers( 7, buffers );
	glDeleteVertexArrays( 1, &m_VertexArray );

	m_VertexArray      = 0;
	m_PositionBuffer   = 0;
	m_NormalBuffer     = 0;
	m_UVBuffer         = 0;
	m_TangentBuffer    = 0;
	m_IndexBuffer      = 0;
	m_BoneIndexBuffer  = 0;
	m_BoneWeightBuffer = 0;
}

void MeshBuffers::Bind() const
{
	glBindVertexArray( m_VertexArray );
}

void MeshBuffers::Unbind() const
{
	glBindVertexArray( 0 );
}

void MeshBuffers::DrawRange( u32 indexOffset, u32 indexCount ) const
{
	const u64 byteOffset = static_cast<u64>( indexOffset ) * sizeof( u32 );
	glDrawElements( GL_TRIANGLES, indexCount, GL_UNSIGNED_INT, reinterpret_cast<const void*>( byteOffset ) );
}
