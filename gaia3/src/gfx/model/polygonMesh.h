#pragma once

#include <core/types.h>
#include <gfx/model/modelData.h>
#include <math/matrix.h>
#include <math/vector.h>

#include <string>
#include <vector>

// Note: One corner of a polygon. It points at a shared position, and at its own UV and normal, so a cube corner is one
// position used by the corners of three faces. kNoIndex marks a corner without a UV or a normal
struct PolygonCorner
{
	static constexpr u32 kNoIndex = ~0u;

	u32 position = 0;
	u32 uv       = kNoIndex;
	u32 normal   = kNoIndex;
};

// Note: A face with any number of corners, three or more, in counter-clockwise order seen from its front. Its corners
// are cornerCount entries of PolygonMesh::corners starting at firstCorner
struct Polygon
{
	u32         firstCorner = 0;
	u32         cornerCount = 0;
	std::string materialSlot;
};

// Note: How much a bone of the geometry's skin moves a position, the bone counted in its ModelSkin's bones
struct VertexWeight
{
	u32   bone   = 0;
	float weight = 0.0f;

	bool operator==( const VertexWeight& rhs ) const = default;
};

// Note: Two positions joined by a polygon's side, the lower index first
struct PolygonEdge
{
	u32 a = 0;
	u32 b = 0;

	bool operator==( const PolygonEdge& rhs ) const = default;
};

// Note: For each triangle and vertex of a ModelData built from a PolygonMesh, where it came from
struct PolygonMeshLookups
{
	std::vector<u32> triangleToPolygon;
	std::vector<u32> vertexToPosition;
};

// Note: One geometry as the files and modelling tools keep it, for editing: shared positions, polygons with any number
// of corners, and UVs and normals per corner, like an OBJ file's v, vt, vn and f lines. Each polygon names its material,
// the geometry's sub-meshes are its materials in the order they first appear. A model is made of several, placed by the
// nodes of a ModelAsset. Drawing needs a ModelData built from it, which splits corners into vertices and polygons into
// triangles
struct PolygonMesh
{
	std::vector<Vec3> positions;
	std::vector<Vec2> uvs;
	std::vector<Vec3> normals;

	std::vector<PolygonCorner> corners;
	std::vector<Polygon>       polygons;

	// Note: The bones each position follows, one list per position, empty for a geometry nothing skins. Edits that drop
	// or merge positions keep them in step
	std::vector<std::vector<VertexWeight>> weights;

	// Note: Every side of every polygon, each once even when polygons share it, in the order they first appear
	std::vector<PolygonEdge> GetEdges() const;

	// Note: What drawing the polygons as triangles takes, two fewer than its corners for each
	u64 GetTriangleCount() const;

	// Note: The materials in the order they first appear, one per sub-mesh
	std::vector<std::string> GetMaterialSlots() const;

	// Note: Moves, turns and scales every position. Normals follow with the inverse transpose, so they stay at right
	// angles to the surface even under uneven scale. A mirroring transform also reverses the corners, so faces keep
	// facing out
	void Transform( const Matrix44& transform );

	// Note: Adds this geometry to outData as one more mesh called meshName, with one sub-mesh per material, in the order
	// they first appear, and corners with the same position, UV and normal sharing a vertex. Polygons are cut into a fan
	// of triangles from their first corner, which is right for convex polygons. A concave one, like an L shape, could
	// draw triangles outside itself, it would need ear clipping instead. Corners without a normal get a zero normal and
	// without a UV get 0, 0. The lookups grow along, indices within this geometry
	void AppendModelData( ModelData& outData, const std::string& meshName, PolygonMeshLookups* outLookups = nullptr ) const;

	// Note: outData with this geometry alone, as one unnamed mesh
	void BuildModelData( ModelData& outData, PolygonMeshLookups* outLookups = nullptr ) const;
};
