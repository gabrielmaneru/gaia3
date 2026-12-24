#pragma once

#include <core/system/types.h>

struct MatrixPalette;

// The pose of one skinned instance on the GPU. It is filled once a frame, and each draw only binds it. A copy starts empty, as each buffer
// belongs to one instance
class PoseBuffer
{
public:
	PoseBuffer() = default;
	PoseBuffer( const PoseBuffer& ) {}
	PoseBuffer& operator=( const PoseBuffer& );
	~PoseBuffer();

	// Note: An empty palette clears it without using the GPU
	void Upload( const MatrixPalette& palette );

	// Note: Keeps the GPU buffer for the next Upload
	void Clear() { m_MatrixCount = 0; }

	// Note: Frees the GPU buffer, for when its owner stops drawing
	void Destroy();

	bool IsEmpty() const { return m_MatrixCount == 0; }
	u32  GetMatrixCount() const { return m_MatrixCount; }

	// Note: Binds it where the shaders read the pose. Does nothing when it is empty
	void Bind() const;

private:
	u32 m_Buffer      = 0;
	u32 m_MatrixCount = 0;
};
