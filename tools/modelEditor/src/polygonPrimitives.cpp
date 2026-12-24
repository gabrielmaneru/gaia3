#include "polygonPrimitives.h"

#include <core/math/mathHelpers.h>
#include <core/math/topology/box.h>
#include <core/system/log.h>

#include <cmath>
#include <initializer_list>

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
} // namespace

PrimitiveParameters PrimitiveParameters::Make( PrimitiveShape shape )
{
	PrimitiveParameters parameters;
	parameters.shape = shape;
	if( shape == PrimitiveShape::Cylinder )
	{
		parameters.rings = 1;
	}
	return parameters;
}

PolygonMesh PolygonPrimitives::MakeCube( float size )
{
	return MakeBox( Vec3( Scalar( size ) ) );
}

PolygonMesh PolygonPrimitives::MakeBox( const Vec3& size )
{
	GAIA_ASSERT( size.x > 0.0f && size.y > 0.0f && size.z > 0.0f );

	PolygonMesh mesh;
	const Vec3  half = size * Scalar( 0.5f );
	mesh.positions.resize( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( -half, half, mesh.positions.data() );
	mesh.uvs     = { Vec2( 0.0f, 0.0f ), Vec2( 1.0f, 0.0f ), Vec2( 1.0f, 1.0f ), Vec2( 0.0f, 1.0f ) };
	mesh.normals = { Vec3::V_Front, Vec3::V_Back, Vec3::V_Left, Vec3::V_Right, Vec3::V_Down, Vec3::V_Up };

	// Note: kQuads goes counterclockwise like the UVs, so the texture isn't mirrored on any face
	for( u32 face = 0; face < BoxTopology::kFaceCount; ++face )
	{
		const u32( &quad )[4] = BoxTopology::kQuads[face];
		AddPolygon( mesh, { { quad[0], 0, face }, { quad[1], 1, face }, { quad[2], 2, face }, { quad[3], 3, face } } );
	}
	return mesh;
}

PolygonMesh PolygonPrimitives::MakeUVSphere( float radius, u32 segments, u32 rings )
{
	GAIA_ASSERT( radius > 0.0f && segments >= 3 && rings >= 2 );

	// Note: The positions are the top pole, the rings from the top down, and the bottom pole. Each one has its normal
	PolygonMesh mesh;
	mesh.positions.push_back( Vec3( 0.0f, radius, 0.0f ) );
	for( u32 ring = 1; ring < rings; ++ring )
	{
		const float down = ToRadians( 180.0f * static_cast<float>( ring ) / static_cast<float>( rings ) );
		for( u32 segment = 0; segment < segments; ++segment )
		{
			const Vec3 around = GetAroundY( segment, segments ) * Scalar( sinf( down ) );
			mesh.positions.push_back( Vec3( around.x, cosf( down ), around.z ) * Scalar( radius ) );
		}
	}
	mesh.positions.push_back( Vec3( 0.0f, -radius, 0.0f ) );
	for( const Vec3& position : mesh.positions )
	{
		mesh.normals.push_back( position * Scalar( 1.0f / radius ) );
	}

	// Note: The UVs are a grid with one more column than segments, for the seam. The triangles at a pole use the middle of their column, so the last
	// UV of the pole isn't used
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		for( u32 column = 0; column <= segments; ++column )
		{
			const float middle = ( ring == 0 || ring == rings ) && column < segments ? 0.5f : 0.0f;
			mesh.uvs.push_back( Vec2( ( static_cast<float>( column ) + middle ) / static_cast<float>( segments ), 1.0f - static_cast<float>( ring ) / static_cast<float>( rings ) ) );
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

PolygonMesh PolygonPrimitives::MakeCylinder( float radius, float depth, u32 segments, u32 rings )
{
	GAIA_ASSERT( radius > 0.0f && depth > 0.0f && segments >= 3 && rings >= 1 );

	// Note: The positions are the rings from the top down. The normals are one for each segment, then the top's and the bottom's
	PolygonMesh mesh;
	for( u32 ring = 0; ring <= rings; ++ring )
	{
		const float y = depth * ( 0.5f - static_cast<float>( ring ) / static_cast<float>( rings ) );
		for( u32 segment = 0; segment < segments; ++segment )
		{
			mesh.positions.push_back( GetAroundY( segment, segments ) * Scalar( radius ) + Vec3( 0.0f, y, 0.0f ) );
		}
	}
	for( u32 segment = 0; segment < segments; ++segment )
	{
		mesh.normals.push_back( GetAroundY( segment, segments ) );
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

PolygonMesh PolygonPrimitives::Make( const PrimitiveParameters& parameters )
{
	const PrimitiveParameters& p = parameters;
	switch( p.shape )
	{
	case PrimitiveShape::Cube:
		return p.size.x > 0.0f && p.size.y > 0.0f && p.size.z > 0.0f ? MakeBox( p.size ) : PolygonMesh();
	case PrimitiveShape::UVSphere:
		return p.radius > 0.0f && p.segments >= 3 && p.rings >= 2 ? MakeUVSphere( p.radius, p.segments, p.rings ) : PolygonMesh();
	case PrimitiveShape::Cylinder:
		return p.radius > 0.0f && p.depth > 0.0f && p.segments >= 3 && p.rings >= 1 ? MakeCylinder( p.radius, p.depth, p.segments, p.rings ) : PolygonMesh();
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
	default:
		return "";
	}
}
