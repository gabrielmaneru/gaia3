#pragma once

#include <core/system/types.h>

struct ModelDrawData;

// Vertices and triangles on the GPU, drawn in ranges of indices
class MeshBuffers
{
public:
	MeshBuffers()                                = default;
	MeshBuffers( const MeshBuffers& )            = delete;
	MeshBuffers& operator=( const MeshBuffers& ) = delete;
	~MeshBuffers();

	// Note: In place of what it had. Every stream has to have one entry per vertex, but the bones can be missing
	void Create( const ModelDrawData& data );
	void Destroy();

	bool IsEmpty() const { return m_VertexArray == 0; }
	bool HasBones() const { return m_BoneIndexBuffer != 0; }

	// Note: Before any DrawRange
	void Bind() const;
	void Unbind() const;

	void DrawRange( u32 indexOffset, u32 indexCount ) const;

private:
	u32 m_VertexArray    = 0;
	u32 m_PositionBuffer = 0;
	u32 m_NormalBuffer   = 0;
	u32 m_UVBuffer       = 0;
	u32 m_TangentBuffer  = 0;
	u32 m_IndexBuffer    = 0;

	// Note: Only made for a model something moves
	u32 m_BoneIndexBuffer  = 0;
	u32 m_BoneWeightBuffer = 0;
};
