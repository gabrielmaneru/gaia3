#pragma once

#include <core/math/boundingBox.h>
#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

// A camera's projection to the pixels of a render target, from its top left, for the points of one space. modelView
// takes them to the view, only for their depth along it
struct ScreenProjection
{
	Matrix44 modelViewProjection;
	Matrix44 modelView;
	rect     size = {};

	// Note: False for a point behind the camera
	bool Project( const Vec3& point, Vec2& outPixel ) const;
	bool Project( const Vec3& point, Vec2& outPixel, float& outDepth ) const;

	// Note: From the near plane through the pixel, in the points' space, false for a projection that flattens
	bool GetPixelRay( const Vec2& pixel, Vec3& outOrigin, Vec3& outDirection ) const;
};

// The nearest triangle and its depth at each pixel of an area, rasterized on the CPU, to tell what is seen
class DepthMap
{
public:
	// Note: Triangles reaching behind the camera are left out
	void Build( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const ScreenProjection& projection, const BoundingBox2D& area );

	// Note: Against the nearest triangle's depth at the exact point, so a vertex isn't hidden by its own faces. Seen
	// where nothing covers the pixel or the point is within tolerance of the triangle
	bool IsVisible( const Vec2& pixel, float depth, float tolerance ) const;

	// Note: The triangles nearest at some pixel, numbered as in the indices, a third of their first index
	std::vector<u32> GetSeenTriangles() const;

private:
	// Note: Depth over w and one over w go straight across the screen, so their ratio follows perspective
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
