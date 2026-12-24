#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/model/modelDrawData.h>
#include <core/system/types.h>

#include <string>
#include <vector>

// Note: kNoIndex when the vertex has no UV or normal
struct PolygonVertex
{
	static constexpr u32 kNoIndex = ~0u;

	u32 position = 0;
	u32 uv       = kNoIndex;
	u32 normal   = kNoIndex;
};

// Note: Counterclockwise seen from its front
struct Polygon
{
	u32         firstVertex = 0;
	u32         vertexCount = 0;
	std::string materialSlot;
};

// Note: bone is an index into the bones of ModelSource::Skin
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

// A geometry as modeling tools have it: polygons with any number of vertices, each with its UV and normal
struct PolygonMesh
{
	std::vector<Vec3> positions;
	std::vector<Vec2> uvs;
	std::vector<Vec3> normals;

	std::vector<PolygonVertex> vertices;
	std::vector<Polygon>       polygons;

	// Note: A list for each position. Empty when the geometry isn't skinned
	std::vector<std::vector<VertexWeight>> weights;

	// Note: One for each sub-mesh, in the order they appear
	std::vector<std::string> GetMaterialSlots() const;

	// Note: A matrix that mirrors also reverses the polygons, so they still face out
	void Transform( const Matrix44& transform );

	// Todo: Polygons are cut in a fan from their first vertex, which is wrong for concave ones
	void AppendDrawData( ModelDrawData& outData, const std::string& meshName, PolygonMeshLookups* outLookups = nullptr ) const;

	void BuildDrawData( ModelDrawData& outData, PolygonMeshLookups* outLookups = nullptr ) const;
};
