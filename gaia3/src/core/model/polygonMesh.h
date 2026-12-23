#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/model/modelDrawData.h>
#include <core/system/types.h>

#include <string>
#include <vector>

// Note: kNoIndex marks a vertex without a UV or a normal
struct PolygonVertex
{
	static constexpr u32 kNoIndex = ~0u;

	u32 position = 0;
	u32 uv       = kNoIndex;
	u32 normal   = kNoIndex;
};

// Note: Counter-clockwise seen from its front
struct Polygon
{
	u32         firstVertex = 0;
	u32         vertexCount = 0;
	std::string materialSlot;
};

// Note: bone counts in its ModelSource::Skin's bones
struct VertexWeight
{
	u32   bone   = 0;
	float weight = 0.0f;

	bool operator==( const VertexWeight& rhs ) const = default;
};

struct PolygonMeshLookups
{
	std::vector<u32> triangleToPolygon;
	std::vector<u32> vertexToPosition;
};

// One geometry as modeling tools keep it, polygons with any number of vertices and UVs and normals per vertex
struct PolygonMesh
{
	std::vector<Vec3> positions;
	std::vector<Vec2> uvs;
	std::vector<Vec3> normals;

	std::vector<PolygonVertex> vertices;
	std::vector<Polygon>       polygons;

	// Note: One list per position, empty for a geometry nothing skins
	std::vector<std::vector<VertexWeight>> weights;

	// Note: One per sub-mesh, in the order they first appear
	std::vector<std::string> GetMaterialSlots() const;

	// Note: A mirroring transform also reverses the vertices, so faces keep facing out
	void Transform( const Matrix44& transform );

	// Todo: Polygons are cut into a fan from their first vertex, a concave one would need ear clipping
	void AppendDrawData( ModelDrawData& outData, const std::string& meshName, PolygonMeshLookups* outLookups = nullptr ) const;

	void BuildDrawData( ModelDrawData& outData, PolygonMeshLookups* outLookups = nullptr ) const;
};
