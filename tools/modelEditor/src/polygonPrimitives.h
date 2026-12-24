#pragma once

#include <core/math/vector.h>
#include <core/model/polygonMesh.h>
#include <core/system/types.h>

enum class PrimitiveShape
{
	None,
	Cube,
	UVSphere,
	Cylinder,
	Capsule
};

// Note: The sizes of a primitive, kept so it can be made again with others. The defaults are Blender's, and each shape only uses some
struct PrimitiveParameters
{
	PrimitiveShape shape = PrimitiveShape::None;

	// Note: The width, height and depth of the cube, along X, Y and Z
	Vec3 size = Vec3( 2.0f, 2.0f, 2.0f );

	float radius = 1.0f;

	// Note: The length of the cylinder or the capsule, along Y. The capsule's has its round ends
	float depth = 2.0f;

	// Note: How many times larger the top is than the bottom, along X and Z. The cylinder and the capsule only use X, for their radius
	Vec2 topScale = Vec2( 1.0f, 1.0f );

	// Note: The number of sides around the sphere, the cylinder or the capsule
	u32 segments = 32;

	// Note: The number of bands of the sphere from pole to pole, or of the cylinder along its side, or of each round end of the capsule
	u32 rings = 16;

	static PrimitiveParameters Make( PrimitiveShape shape );
};

// Simple shapes to start a model from, like the Add Mesh menu of Blender
namespace PolygonPrimitives
{
// Note: All are centered on the origin with Y up, and have UVs, normals and the default material

// Note: Each face has the whole texture
PolygonMesh MakeCube( float size );
PolygonMesh MakeBox( const Vec3& size, const Vec2& topScale = Vec2( 1.0f, 1.0f ) );

// Note: Smooth quads, with triangles at the poles. The texture goes around once, with its seam at +Z
PolygonMesh MakeUVSphere( float radius, u32 segments, u32 rings );

// Note: The side is smooth and has rings bands of quads. Each cap is one flat polygon. The UVs of the side fill the bottom half of the
// texture, and the caps are circles in the top half
PolygonMesh MakeCylinder( float radius, float depth, u32 segments, u32 rings = 1, float topScale = 1.0f );

// Note: Two spheres and the cone that touches both, smooth. depth goes from end to end, so it has to be more than both diameters
PolygonMesh MakeCapsule( float radius, float depth, u32 segments, u32 rings, float topScale = 1.0f );

// Note: Empty when there is no shape or its sizes aren't valid
PolygonMesh Make( const PrimitiveParameters& parameters );

// Note: The names of Blender, which has no Capsule
const char* GetName( PrimitiveShape shape );
} // namespace PolygonPrimitives
