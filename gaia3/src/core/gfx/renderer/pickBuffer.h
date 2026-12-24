#pragma once

#include <core/system/types.h>

#include <vector>

// Note: 0 is no object
struct PickPixel
{
	u32 object   = 0;
	u32 triangle = 0;
};

// Note: The destructor doesn't release anything. Call Destroy while the OpenGL context is alive
class PickBuffer
{
public:
	bool Resize( rect size );
	void Destroy();

	void BindAndClear() const;

	// Note: x and y count from the top left, like the mouse. outSize is smaller when the area goes out of the buffer
	std::vector<PickPixel> Read( int x, int y, int radius, rect& outSize, int& outCenterX, int& outCenterY ) const;

	rect GetSize() const { return m_Size; }

	// Note: Finds the hit nearest to the center, so a click right beside a thin object still selects it
	static bool FindNearestHit( const std::vector<PickPixel>& pixels, rect size, int centerX, int centerY, PickPixel& outPixel );

private:
	u32  m_Framebuffer = 0;
	u32  m_IdBuffer    = 0;
	u32  m_DepthBuffer = 0;
	rect m_Size        = {};
};
