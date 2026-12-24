#include "rasterizer.h"

#include <core/math/geometry/polygon.h>
#include <core/math/geometry/raycast.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

#include <cmath>

namespace
{
constexpr u32 kNoTriangle = ~0u;
} // namespace

bool ScreenProjection::Project( const Vec3& point, Vec2& outPixel ) const
{
	const Vec4 clip = modelViewProjection * Vec4( point, 1.0f );
	if( clip.w <= 0.0001f )
		return false;

	// Note: Y goes up in clip space and down in pixels
	outPixel = Vec2( ( clip.x / clip.w * 0.5f + 0.5f ) * static_cast<float>( size.x ), ( 0.5f - clip.y / clip.w * 0.5f ) * static_cast<float>( size.y ) );
	return true;
}

bool ScreenProjection::Project( const Vec3& point, Vec2& outPixel, float& outDepth ) const
{
	outDepth = -TransformPoint( modelView, point ).z;
	return Project( point, outPixel );
}

bool ScreenProjection::GetPixelRay( const Vec2& pixel, Vec3& outOrigin, Vec3& outDirection ) const
{
	Ray ray;
	if( !MakeScreenRay( modelViewProjection, pixel, Vec2( static_cast<float>( size.x ), static_cast<float>( size.y ) ), ray ) )
		return false;

	outOrigin    = ray.origin;
	outDirection = ray.direction;
	return true;
}

void DepthMap::Build( const std::vector<Vec3>& positions, const std::vector<u32>& indices, const ScreenProjection& projection, const BoundingBox2D& area )
{
	m_Left   = Max( static_cast<int>( std::floor( area.min.x ) ), 0 );
	m_Top    = Max( static_cast<int>( std::floor( area.min.y ) ), 0 );
	m_Width  = Max( Min( static_cast<int>( std::ceil( area.max.x ) ), projection.size.x ) - m_Left, 0 );
	m_Height = Max( Min( static_cast<int>( std::ceil( area.max.y ) ), projection.size.y ) - m_Top, 0 );
	m_Triangles.clear();
	m_Nearest.assign( area.IsEmpty() ? 0 : static_cast<u64>( m_Width ) * m_Height, kNoTriangle );
	std::vector<float> depths( m_Nearest.size(), 0.0f );

	for( u64 i = 0; i + 2 < indices.size() && !m_Nearest.empty(); i += 3 )
	{
		ScreenTriangle triangle;
		bool           bInFront = true;
		triangle.number         = static_cast<u32>( i / 3 );
		for( int k = 0; k < 3 && bInFront; ++k )
		{
			const Vec3& position = positions[indices[i + k]];
			const float w        = ( projection.modelViewProjection * Vec4( position, 1.0f ) ).w;
			float       depth    = 0.0f;

			bInFront               = w > eps_6 && projection.Project( position, triangle.pixels[k], depth );
			triangle.inverseW[k]   = 1.0f / w;
			triangle.depthOverW[k] = depth / w;
		}
		Vec3 unused;
		if( !bInFront || !GetBarycentric( triangle.pixels[0], triangle.pixels[1], triangle.pixels[2], triangle.pixels[0], unused ) )
			continue;

		// Note: Fills the pixels whose center is inside the triangle, when it is nearer than what they have. Both sides of a triangle count
		BoundingBox2D bounds;
		for( const Vec2& pixel : triangle.pixels )
		{
			bounds.Add( pixel );
		}
		const int left   = Max( static_cast<int>( std::floor( bounds.min.x ) ), m_Left );
		const int right  = Min( static_cast<int>( std::ceil( bounds.max.x ) ), m_Left + m_Width );
		const int top    = Max( static_cast<int>( std::floor( bounds.min.y ) ), m_Top );
		const int bottom = Min( static_cast<int>( std::ceil( bounds.max.y ) ), m_Top + m_Height );
		const u32 index  = static_cast<u32>( m_Triangles.size() );
		bool      bUsed  = false;
		for( int y = top; y < bottom; ++y )
		{
			for( int x = left; x < right; ++x )
			{
				Vec3 weights;
				GetBarycentric( triangle.pixels[0], triangle.pixels[1], triangle.pixels[2], Vec2( static_cast<float>( x ) + 0.5f, static_cast<float>( y ) + 0.5f ), weights );
				if( weights.x < 0.0f || weights.y < 0.0f || weights.z < 0.0f )
					continue;

				const float depth = triangle.GetDepth( weights );
				const u64   cell  = static_cast<u64>( y - m_Top ) * m_Width + ( x - m_Left );
				if( m_Nearest[cell] == kNoTriangle || depth < depths[cell] )
				{
					m_Nearest[cell] = index;
					depths[cell]    = depth;
					bUsed           = true;
				}
			}
		}
		if( bUsed )
		{
			m_Triangles.push_back( triangle );
		}
	}
}

bool DepthMap::IsVisible( const Vec2& pixel, float depth, float tolerance ) const
{
	const int x = static_cast<int>( std::floor( pixel.x ) ) - m_Left;
	const int y = static_cast<int>( std::floor( pixel.y ) ) - m_Top;
	if( x < 0 || y < 0 || x >= m_Width || y >= m_Height || m_Nearest.empty() )
		return true;

	// Note: Uses the plane of the nearest triangle at the exact point, even beyond its edges
	const u32 nearest = m_Nearest[static_cast<u64>( y ) * m_Width + x];
	if( nearest == kNoTriangle )
		return true;

	const ScreenTriangle& triangle = m_Triangles[nearest];
	Vec3                  weights;
	return !GetBarycentric( triangle.pixels[0], triangle.pixels[1], triangle.pixels[2], pixel, weights ) || depth <= triangle.GetDepth( weights ) + tolerance;
}

std::vector<u32> DepthMap::GetSeenTriangles() const
{
	std::vector<bool> bSeen( m_Triangles.size(), false );
	for( const u32 nearest : m_Nearest )
	{
		if( nearest != kNoTriangle )
		{
			bSeen[nearest] = true;
		}
	}

	std::vector<u32> seen;
	for( u64 i = 0; i < m_Triangles.size(); ++i )
	{
		if( bSeen[i] )
		{
			seen.push_back( m_Triangles[i].number );
		}
	}
	return seen;
}

float DepthMap::ScreenTriangle::GetDepth( const Vec3& weights ) const
{
	return ( weights.x * depthOverW[0] + weights.y * depthOverW[1] + weights.z * depthOverW[2] ) / ( weights.x * inverseW[0] + weights.y * inverseW[1] + weights.z * inverseW[2] );
}
