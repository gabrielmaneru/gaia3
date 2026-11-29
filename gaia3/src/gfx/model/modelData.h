#pragma once

#include <core/types.h>
#include <gfx/material.h>
#include <gfx/model/animation.h>
#include <math/boundingBox.h>
#include <math/vector.h>

#include <array>
#include <string>
#include <vector>

// Note: A range of the model's indices drawn with one material
struct SubMeshData
{
	u32         indexOffset = 0;
	u32         indexCount  = 0;
	std::string materialSlot;
};

// Note: One object or group of the file, drawn as one sub-mesh per material
struct MeshData
{
	std::string              name;
	std::vector<SubMeshData> subMeshes;
};

// Note: What every importer fills in whatever the file format
struct ModelData
{
	// Note: One entry per vertex in every stream, shared by every mesh of the model
	std::vector<Vec3> positions;
	std::vector<Vec3> normals;
	std::vector<Vec2> uvs;

	// Note: The direction the texture's U runs along the surface, xyz, and in w the side the V direction is on, +1 or
	// -1, so the bitangent is cross( normal, tangent ) * w. Filled by ComputeTangents when the importer has none
	std::vector<Vec4> tangents;

	// Note: For models something moves, the palette entries of skeleton each vertex follows and how much, up to four,
	// with weights adding up to 1. Unused slots have weight 0. Empty for a model nothing moves
	std::vector<std::array<u32, 4>> boneIndices;
	std::vector<Vec4>               boneWeights;
	ModelSkeleton                   skeleton;

	std::vector<u32>      indices;
	std::vector<MeshData> meshes;

	// Note: Material files the model names, the materials themselves are found by name in every scanned .mtl
	std::vector<std::string> materialLibraries;

	// Note: Materials the model holds itself, as FBX files keep them, found by name before the libraries
	std::vector<MaterialData> materials;

	// Note: Works out tangents from positions, normals and UVs, for normal maps. Needs every other stream filled
	void ComputeTangents();

	// Note: Bounding volumes around the vertices the triangles use, the whole model's, one mesh's or one sub-mesh's.
	// Empty for an index out of range or a model without triangles
	AABB GetBoundingVolume() const;
	AABB GetMeshBoundingVolume( u64 meshIndex ) const;
	AABB GetSubMeshBoundingVolume( u64 meshIndex, u64 subMeshIndex ) const;

	u64 GetTriangleCount() const { return indices.size() / 3; }
};
