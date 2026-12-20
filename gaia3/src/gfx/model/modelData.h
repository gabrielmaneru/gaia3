#pragma once

#include <animation/animation.h>
#include <core/types.h>
#include <gfx/material.h>
#include <gfx/model/matrixPalette.h>
#include <math/boundingBox.h>
#include <math/vector.h>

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

struct ModelData
{
	// Note: One entry per vertex in every stream, shared by every mesh
	std::vector<Vec3> positions;
	std::vector<Vec3> normals;
	std::vector<Vec2> uvs;

	// Note: w is the side the V direction is on, the bitangent is cross( normal, tangent ) * w
	std::vector<Vec4> tangents;

	// Note: Up to four palette entries per vertex, weights adding up to 1, empty for a model nothing moves
	std::vector<std::array<u32, 4>> boneIndices;
	std::vector<Vec4>               boneWeights;
	SkeletonData                    skeletonData;
	MatrixPaletteData               palette;
	AnimationLibrary                animationLib;

	std::vector<u32>      indices;
	std::vector<MeshData> meshes;

	// Note: Found by name in every scanned .mtl
	std::vector<std::string> materialLibraries;

	// Note: Found by name before the libraries
	std::vector<MaterialData> materials;

	void ComputeTangents();

	// Note: Empty for an index out of range or a model without triangles
	BoundingBox GetBoundingVolume() const;
	BoundingBox Editor_GetMeshBoundingVolume( u64 meshIndex ) const;
	BoundingBox Editor_GetSubMeshBoundingVolume( u64 meshIndex, u64 subMeshIndex ) const;

	u64 GetTriangleCount() const { return indices.size() / 3; }
};
