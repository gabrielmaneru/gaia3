#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// Projects points to the pixels of a render target, counted from the top left. modelView is only used for the depth of the points
struct ScreenProjection
{
	Matrix44 modelViewProjection;
	Matrix44 modelView;
	rect     size = {};

	// Note: Returns false for a point behind the camera
	bool Project( const Vec3& point, Vec2& outPixel ) const;
	bool Project( const Vec3& point, Vec2& outPixel, float& outDepth ) const;

	// Note: The ray from the near plane through the pixel, in the space of the points. Returns false when the projection has no inverse
	bool GetPixelRay( const Vec2& pixel, Vec3& outOrigin, Vec3& outDirection ) const;
};

// The nearest triangle and its depth at each pixel of an area, rasterized on the CPU to know what can be seen
class DepthMap
{
public:
	// Note: Triangles that go behind the camera are left out
	void Build( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const ScreenProjection& projection, const BoundingBox2D& area );

	// Note: Compares with the nearest triangle's depth at the exact point, so a vertex isn't hidden by its own faces. It is visible when nothing
	// covers the pixel, or when it is within tolerance of the triangle
	bool IsVisible( const Vec2& pixel, float depth, float tolerance ) const;

	// Note: The index of every triangle that is the nearest one at some pixel
	std::vector<u32> GetSeenTriangles() const;

private:
	// Note: depth / w and 1 / w change linearly over the screen, so dividing them gives the depth with perspective
	struct ScreenTriangle
	{
		Vec2  pixels[3];
		float inverseW[3];
		float depthOverW[3];
		u32   number = 0;

		float GetDepth( const Vec3& weights ) const;
	};

	int                         m_Left   = 0;
	int                         m_Top    = 0;
	int                         m_Width  = 0;
	int                         m_Height = 0;
	std::vector<ScreenTriangle> m_Triangles;
	std::vector<u32>            m_Nearest;
};
