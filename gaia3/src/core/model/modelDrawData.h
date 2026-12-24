#pragma once

#include <core/math/boundingBox.h>
#include <core/math/vector.h>
#include <core/model/materialData.h>
#include <core/system/types.h>

#include <array>
#include <string>
#include <vector>

struct SubMeshData
{
	u32         indexOffset = 0;
	u32         indexCount  = 0;
	std::string materialSlot;
};

struct MeshData
{
	std::string              name;
	std::vector<SubMeshData> subMeshes;
};

// The vertices and indices of a model, needed only until the GPU has them
struct ModelDrawData
{
	// Note: Every stream has one entry per vertex. All the meshes share them
	std::vector<Vec3> positions;
	std::vector<Vec3> normals;
	std::vector<Vec2> uvs;

	// Note: The bitangent is cross( normal, tangent ) * w
	std::vector<Vec4> tangents;

	// Note: Up to four entries of the definition's palette for each vertex, with weights that add up to 1. Empty when nothing moves the model
	std::vector<std::array<u32, 4>> boneIndices;
	std::vector<Vec4>               boneWeights;

	std::vector<u32>      indices;
	std::vector<MeshData> meshes;

	// Note: The names of .mtl files, which can be in any folder
	std::vector<std::string> materialLibraries;

	// Note: The model's own materials, which go before the libraries
	std::vector<MaterialData> materials;

	void ComputeTangents();

	// Note: Empty when the index is out of range or there are no triangles
	BoundingBox GetBoundingVolume() const;
	BoundingBox Editor_GetMeshBoundingVolume( u64 meshIndex ) const;
	BoundingBox Editor_GetSubMeshBoundingVolume( u64 meshIndex, u64 subMeshIndex ) const;

	u64 GetTriangleCount() const { return indices.size() / 3; }
};
