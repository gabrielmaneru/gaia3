#pragma once

#include <core/math/vector.h>
#include <core/model/polygonMesh.h>
#include <core/system/types.h>

enum class PrimitiveShape
{
	None,
	Cube,
	UVSphere,
	Cylinder
};

// Note: What a primitive is made from, so it can be made again with other sizes. Blender's defaults, each shape uses
// its own
struct PrimitiveParameters
{
	PrimitiveShape shape = PrimitiveShape::None;

	// Note: The cube's width, height and depth, along X, Y and Z
	Vec3 size = Vec3( 2.0f, 2.0f, 2.0f );

	float radius = 1.0f;

	// Note: The cylinder's, along Y
	float depth = 2.0f;

	// Note: Around the sphere's equator and the cylinder's caps
	u32 segments = 32;

	// Note: The sphere's bands from pole to pole, the cylinder's along its sides
	u32 rings = 16;

	static PrimitiveParameters Make( PrimitiveShape shape );
};

// Simple shapes to start modeling from, like Blender's Add Mesh menu
namespace PolygonPrimitives
{
// Note: Centered on the origin with Y up, with UVs and normals, on the default material

// Note: Each face's UVs cover the whole texture
PolygonMesh MakeCube( float size );
PolygonMesh MakeBox( const Vec3& size );

// Note: Quads with a triangle fan at each pole, smooth, the UVs wrapped around once with a seam at +Z
PolygonMesh MakeUVSphere( float radius, u32 segments, u32 rings );

// Note: Smooth quad sides in rings bands, and a flat n-gon cap at each end. The sides' UVs fill the bottom half, the
// caps are circles in the top half
PolygonMesh MakeCylinder( float radius, float depth, u32 segments, u32 rings = 1 );

// Note: Empty for no shape or sizes it can't be made with
PolygonMesh Make( const PrimitiveParameters& parameters );

// Note: Like Blender's, Cube, UV Sphere, Cylinder
const char* GetName( PrimitiveShape shape );
} // namespace PolygonPrimitives
