#pragma once

#include <core/system/types.h>

struct MatrixPalette;

// Note: One skinned instance's pose on the GPU, filled once a frame so each of its draws only binds it. A copy starts
// empty, as a buffer belongs to one instance
class PoseBuffer
{
public:
	PoseBuffer() = default;
	PoseBuffer( const PoseBuffer& ) {}
	PoseBuffer& operator=( const PoseBuffer& );
	~PoseBuffer();

	// Note: An empty palette only clears it, without touching the GPU
	void Upload( const MatrixPalette& palette );

	// Note: Keeps the buffer for the next Upload
	void Clear() { m_MatrixCount = 0; }

	// Note: Frees the buffer, for when its owner stops drawing
	void Destroy();

	bool IsEmpty() const { return m_MatrixCount == 0; }
	u32  GetMatrixCount() const { return m_MatrixCount; }

	// Note: To the binding the shaders read the pose from, does nothing while empty
	void Bind() const;

private:
	u32 m_Buffer      = 0;
	u32 m_MatrixCount = 0;
};
