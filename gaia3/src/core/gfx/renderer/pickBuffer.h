#pragma once

#include <core/system/types.h>

#include <vector>

// Note: object 0 is none
struct PickPixel
{
	u32 object   = 0;
	u32 triangle = 0;
};

// Note: Call Destroy while the OpenGL context is alive, the destructor does not release anything
class PickBuffer
{
public:
	bool Resize( rect size );
	void Destroy();

	void BindAndClear() const;

	// Note: x and y count from the top left like the mouse, outSize is after cutting to the buffer
	std::vector<PickPixel> Read( int x, int y, int radius, rect& outSize, int& outCenterX, int& outCenterY ) const;

	rect GetSize() const { return m_Size; }

	// Note: So a click just beside a thin object still hits it
	static bool FindNearestHit( const std::vector<PickPixel>& pixels, rect size, int centerX, int centerY, PickPixel& outPixel );

private:
	u32  m_Framebuffer = 0;
	u32  m_IdBuffer    = 0;
	u32  m_DepthBuffer = 0;
	rect m_Size        = {};
};
