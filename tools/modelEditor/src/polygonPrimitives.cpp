#include "polygonPrimitives.h"

#include <core/math/geometry/polygon.h>
#include <core/math/mathHelpers.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <cmath>
#include <initializer_list>
#include <vector>

namespace
{
void AddPolygon( PolygonMesh& mesh, std::initializer_list<PolygonVertex> vertices )
{
	Polygon polygon;
	polygon.firstVertex = static_cast<u32>( mesh.vertices.size() );
	polygon.vertexCount = static_cast<u32>( vertices.size() );
	mesh.vertices.insert( mesh.vertices.end(), vertices );
	mesh.polygons.push_back( polygon );
}

// Note: Turns around Y, from +Z at 0 toward +X
Vec3 GetAroundY( u32 segment, u32 segments )
{
	const float angle = ToRadians( 360.0f * static_cast<float>( segment ) / static_cast<float>( segments ) );
	return Vec3( sinf( angle ), 0.0f, cosf( angle ) );
}

// A ring of a round shape. The up of its normals is the sine of their angle over the ground
struct RoundRing
{
	float radius   = 0.0f;
	float y        = 0.0f;
	float normalUp = 0.0f;
};

// Note: From the top down. The first ring and the last one are the poles
PolygonMesh MakeRoundShape( const std::vector<RoundRing>& shape, u32 segments )
{
	// Note: The positions are the top pole, the rings from the top down, and the bottom pole. Each one has its normal
	PolygonMesh mesh;
	const u32   rings = static_cast<u32>( shape.size() - 1 );
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		const bool   bPole = ring == 0 || ring == rings;
		const Scalar flat( bPole ? 0.0f : sqrtf( 1.0f - shape[ring].normalUp * shape[ring].normalUp ) );
		for( u32 segment = 0; segment < ( bPole ? 1 : segments ); ++segment )
		{
			const Vec3 around = GetAroundY( segment, segments );
			mesh.positions.push_back( ( bPole ? Vec3::V_Zero : around * Scalar( shape[ring].radius ) ) + Vec3( 0.0f, shape[ring].y, 0.0f ) );
			mesh.normals.push_back( around * flat + Vec3( 0.0f, shape[ring].normalUp, 0.0f ) );
		}
	}

	// Note: The UVs are a grid with one more column than segments, for the seam, and its rows are as far apart as the rings. The triangles at a
	// pole use the middle of their column, so the last UV of the pole isn't used
	std::vector<float> lengths = { 0.0f };
	for( u32 ring = 1; ring <= rings; ++ring )
	{
		lengths.push_back( lengths.back() + hypotf( shape[ring].radius - shape[ring - 1].radius, shape[ring].y - shape[ring - 1].y ) );
	}
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		for( u32 column = 0; column <= segments; ++column )
		{
			const float middle = ( ring == 0 || ring == rings ) && column < segments ? 0.5f : 0.0f;
			mesh.uvs.push_back( Vec2( ( static_cast<float>( column ) + middle ) / static_cast<float>( segments ), 1.0f - lengths[ring] / lengths.back() ) );
		}
	}

	const u32 bottom   = static_cast<u32>( mesh.positions.size() - 1 );
	auto      vertexAt = [segments, rings, bottom]( u32 ring, u32 column ) {
		u32 position = 0;
		if( ring == rings )
		{
			position = bottom;
		}
		else if( ring > 0 )
		{
			position = 1 + ( ring - 1 ) * segments + column % segments;
		}
		return PolygonVertex{ position, ring * ( segments + 1 ) + column, position };
	};

	// Note: Each quad goes down its left side and up its right one, counterclockwise from outside
	for( u32 ring = 0; ring < rings; ++ring )
	{
		for( u32 column = 0; column < segments; ++column )
		{
			if( ring == 0 )
			{
				AddPolygon( mesh, { vertexAt( 0, column ), vertexAt( 1, column ), vertexAt( 1, column + 1 ) } );
			}
			else if( ring == rings - 1 )
			{
				AddPolygon( mesh, { vertexAt( ring, column ), vertexAt( rings, column ), vertexAt( ring, column + 1 ) } );
			}
			else
			{
				AddPolygon( mesh, { vertexAt( ring, column ), vertexAt( ring + 1, column ), vertexAt( ring + 1, column + 1 ), vertexAt( ring, column + 1 ) } );
			}
		}
	}
	return mesh;
}
} // namespace

PrimitiveParameters PrimitiveParameters::Make( PrimitiveShape shape )
{
	PrimitiveParameters parameters;
	parameters.shape = shape;
	if( shape == PrimitiveShape::Cylinder )
	{
		parameters.rings = 1;
	}
	if( shape == PrimitiveShape::Capsule )
	{
		parameters.radius = 0.5f;
		parameters.rings  = 8;
	}
	return parameters;
}

PolygonMesh PolygonPrimitives::MakeCube( float size )
{
	return MakeBox( Vec3( Scalar( size ) ) );
}

PolygonMesh PolygonPrimitives::MakeBox( const Vec3& size, const Vec2& topScale )
{
	GAIA_ASSERT( size.x > 0.0f && size.y > 0.0f && size.z > 0.0f && topScale.x > 0.0f && topScale.y > 0.0f );

	PolygonMesh mesh;
	const Vec3  half = size * Scalar( 0.5f );
	mesh.positions.resize( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( -half, half, mesh.positions.data() );
	for( Vec3& position : mesh.positions )
	{
		if( position.y > 0.0f )
		{
			position = Vec3( position.x * topScale.x, position.y, position.z * topScale.y );
		}
	}
	mesh.uvs = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 0.0f ), Vec2( 1.0f, 1.0f ), Vec2( 0.0f, 1.0f ) };

	// Note: kQuads goes counterclockwise like the UVs, so the texture isn't mirrored on any face
	for( u32 face = 0; face < BoxTopology::kFaceCount; ++face )
	{
		const u32( &quad )[4] = BoxTopology::kQuads[face];
		AddPolygon( mesh, { { quad[0], 0, face }, { quad[1], 1, face }, { quad[2], 2, face }, { quad[3], 3, face } } );
		mesh.normals.push_back( GetPolygonNormal( { mesh.positions[quad[0]], mesh.positions[quad[1]], mesh.positions[quad[2]], mesh.positions[quad[3]] } ) );
	}
	return mesh;
}

PolygonMesh PolygonPrimitives::MakeUVSphere( float radius, u32 segments, u32 rings )
{
	GAIA_ASSERT( radius > 0.0f && segments >= 3 && rings >= 2 );

	std::vector<RoundRing> shape;
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		const float down = ToRadians( 180.0f * static_cast<float>( ring ) / static_cast<float>( rings ) );
		shape.push_back( { radius * sinf( down ), radius * cosf( down ), cosf( down ) } );
	}
	return MakeRoundShape( shape, segments );
}

PolygonMesh PolygonPrimitives::MakeCylinder( float radius, float depth, u32 segments, u32 rings, float topScale )
{
	GAIA_ASSERT( radius > 0.0f && depth > 0.0f && segments >= 3 && rings >= 1 && topScale > 0.0f );

	// Note: The positions are the rings from the top down. The normals are one for each segment, then the top's and the bottom's
	PolygonMesh mesh;
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		const float down       = static_cast<float>( ring ) / static_cast<float>( rings );
		const float y          = depth * ( 0.5f - down );
		const float ringRadius = radius * ( topScale + ( 1.0f - topScale ) * down );
		for( u32 segment = 0; segment < segments; ++segment )
		{
			mesh.positions.push_back( GetAroundY( segment, segments ) * Scalar( ringRadius ) + Vec3( 0.0f, y, 0.0f ) );
		}
	}
	for( u32 segment = 0; segment < segments; ++segment )
	{
		// Note: The sides look up when the top is smaller
		mesh.normals.push_back( Normalize( GetAroundY( segment, segments ) * Scalar( depth ) + Vec3( 0.0f, radius * ( 1.0f - topScale ), 0.0f ) ) );
	}
	const u32 topNormal = segments;
	mesh.normals.push_back( Vec3::V_Up );
	mesh.normals.push_back( Vec3::V_Down );

	// Note: The UVs are the rows of the sides from the bottom up, with one more column for the seam, and then the two caps. Each cap is seen from
	// outside, so neither is mirrored
	for( u32 row = 0; row <= rings; ++row )
	{
		for( u32 column = 0; column <= segments; ++column )
		{
			mesh.uvs.push_back( Vec2( static_cast<float>( column ) / static_cast<float>( segments ), 0.5f * static_cast<float>( row ) / static_cast<float>( rings ) ) );
		}
	}
	const u32 topCapUV = ( rings + 1 ) * ( segments + 1 );
	for( const float mirror : { 1.0f, -1.0f } )
	{
		const float centerU = mirror > 0.0f ? 0.25f : 0.75f;
		for( u32 segment = 0; segment < segments; ++segment )
		{
			const Vec3 around = GetAroundY( segment, segments );
			mesh.uvs.push_back( Vec2( centerU + mirror * 0.25f * around.x, 0.75f - 0.25f * around.z ) );
		}
	}

	// Note: Goes over the bands from the top. The rows of UVs go from the bottom, so the upper ring has the higher row
	for( u32 ring = 0; ring < rings; ++ring )
	{
		const u32 upper   = ring * segments;
		const u32 lower   = upper + segments;
		const u32 upperUV = ( rings - ring ) * ( segments + 1 );
		const u32 lowerUV = upperUV - ( segments + 1 );
		for( u32 column = 0; column < segments; ++column )
		{
			const u32 next = ( column + 1 ) % segments;
			AddPolygon( mesh, {
			                      { upper + column, upperUV + column, column },
			                      { lower + column, lowerUV + column, column },
			                      { lower + next, lowerUV + column + 1, next },
			                      { upper + next, upperUV + column + 1, next },
			                  } );
		}
	}

	Polygon top;
	top.firstVertex = static_cast<u32>( mesh.vertices.size() );
	top.vertexCount = segments;
	for( u32 segment = 0; segment < segments; ++segment )
	{
		mesh.vertices.push_back( PolygonVertex{ segment, topCapUV + segment, topNormal } );
	}
	mesh.polygons.push_back( top );

	// Note: The bottom cap is seen from below, so it goes in the opposite order
	Polygon bottom;
	bottom.firstVertex = static_cast<u32>( mesh.vertices.size() );
	bottom.vertexCount = segments;
	for( u32 segment = segments; segment-- > 0; )
	{
		mesh.vertices.push_back( PolygonVertex{ rings * segments + segment, topCapUV + segments + segment, topNormal + 1 } );
	}
	mesh.polygons.push_back( bottom );
	return mesh;
}

PolygonMesh PolygonPrimitives::MakeCapsule( float radius, float depth, u32 segments, u32 rings, float topScale )
{
	const float topRadius = radius * topScale;
	GAIA_ASSERT( radius > 0.0f && topRadius > 0.0f && segments >= 3 && rings >= 1 && depth > 2.0f * Max( radius, topRadius ) );

	// Note: The cone touches both spheres where their normals look up by the same angle, whose sine is the difference of the radii over the
	// distance between the centers
	const float            topY    = depth * 0.5f - topRadius;
	const float            bottomY = radius - depth * 0.5f;
	const float            touch   = asinf( ( radius - topRadius ) / ( topY - bottomY ) );
	const float            quarter = 0.5f * kPi;
	std::vector<RoundRing> shape;
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		const float angle = quarter + ( touch - quarter ) * static_cast<float>( ring ) / static_cast<float>( rings );
		shape.push_back( { topRadius * cosf( angle ), topY + topRadius * sinf( angle ), sinf( angle ) } );
	}
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		const float angle = touch - ( touch + quarter ) * static_cast<float>( ring ) / static_cast<float>( rings );
		shape.push_back( { radius * cosf( angle ), bottomY + radius * sinf( angle ), sinf( angle ) } );
	}
	return MakeRoundShape( shape, segments );
}

PolygonMesh PolygonPrimitives::Make( const PrimitiveParameters& parameters )
{
	const PrimitiveParameters& p = parameters;
	if( p.topScale.x <= 0.0f || p.topScale.y <= 0.0f )
		return PolygonMesh();

	switch( p.shape )
	{
	case PrimitiveShape::Cube:
		return p.size.x > 0.0f && p.size.y > 0.0f && p.size.z > 0.0f ? MakeBox( p.size, p.topScale ) : PolygonMesh();
	case PrimitiveShape::UVSphere:
		return p.radius > 0.0f && p.segments >= 3 && p.rings >= 2 ? MakeUVSphere( p.radius, p.segments, p.rings ) : PolygonMesh();
	case PrimitiveShape::Cylinder:
		return p.radius > 0.0f && p.depth > 0.0f && p.segments >= 3 && p.rings >= 1 ? MakeCylinder( p.radius, p.depth, p.segments, p.rings, p.topScale.x ) : PolygonMesh();
	case PrimitiveShape::Capsule:
		return p.radius > 0.0f && p.depth > 2.0f * p.radius * Max( 1.0f, p.topScale.x ) && p.segments >= 3 && p.rings >= 1 ? MakeCapsule( p.radius, p.depth, p.segments, p.rings, p.topScale.x ) : PolygonMesh();
	default:
		return PolygonMesh();
	}
}

const char* PolygonPrimitives::GetName( PrimitiveShape shape )
{
	switch( shape )
	{
	case PrimitiveShape::Cube:
		return "Cube";
	case PrimitiveShape::UVSphere:
		return "UV Sphere";
	case PrimitiveShape::Cylinder:
		return "Cylinder";
	case PrimitiveShape::Capsule:
		return "Capsule";
	default:
		return "";
	}
}
