#pragma once

#include <core/types.h>

#include <vector>

// Note: What a pixel of the pick pass holds: which object covers it, 0 for none, and which of its triangles
struct PickPixel
{
	u32 object   = 0;
	u32 triangle = 0;
};

// Note: The pick pass's target, two whole numbers per pixel and a depth buffer, read back on the CPU. Call Destroy while
// the OpenGL context is alive, the destructor does not release anything
class PickBuffer
{
public:
	bool Resize( rect size );
	void Destroy();

	// Note: Binds it and clears every pixel to no object
	void BindAndClear() const;

	// Note: The pixels of the square radius pixels around x, y, cut to the buffer, row by row from the top. x and y
	// count from the top left like the mouse. outSize is the square's size after cutting
	std::vector<PickPixel> Read( int x, int y, int radius, rect& outSize, int& outCenterX, int& outCenterY ) const;

	rect GetSize() const { return m_Size; }

	// Note: The pixel holding an object nearest the centre, so a click just beside a thin object still hits it. False
	// when no pixel holds one
	static bool FindNearestHit( const std::vector<PickPixel>& pixels, rect size, int centerX, int centerY, PickPixel& outPixel );

private:
	u32  m_Framebuffer = 0;
	u32  m_IdBuffer    = 0;
	u32  m_DepthBuffer = 0;
	rect m_Size        = {};
};
