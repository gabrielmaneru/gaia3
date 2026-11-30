#pragma once

#include <core/types.h>
#include <gfx/material.h>
#include <gfx/model/animation.h>
#include <gfx/model/modelData.h>
#include <gfx/model/polygonMesh.h>
#include <math/matrix.h>
#include <math/transform.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

class FbxDocument;

// A whole model as the Model Editor edits it, every format reads into one and writes from one
struct ModelAsset
{
	// Note: A node without a geometry only places its children, like a bone or a group
	struct Node
	{
		static constexpr u32 kNoIndex = ~0u;

		std::string name;
		u32         parent = kNoIndex;
		Transform   transform;
		u32         geometry = kNoIndex;

		// Note: Moves only the node's geometry, like FBX's geometric transform
		Transform geometryTransform;

		// Note: The FBX parts its animation changes, empty for nodes that didn't come from FBX
		std::optional<TransformParts> transformParts;

		// Note: "Mesh", "LimbNode" for a bone or "Null" for a group, empty for OBJ
		std::string type;

		// Note: In the file's space
		std::optional<Matrix44> bindPose;

		// Note: 0 for ones made since
		i64 sourceId         = 0;
		i64 sourceGeometryId = 0;

		bool IsBone() const { return type == "LimbNode"; }

		void SetTransform( const Transform& newTransform );
	};

	// Note: FBX's Transform (mesh into bone space when bound) and TransformLink (the bone's place then)
	struct SkinBone
	{
		u32      node = Node::kNoIndex;
		Matrix44 meshBindMatrix;
		Matrix44 boneBindMatrix;
		i64      sourceId = 0;
	};

	// Note: Each position's weights are in PolygonMesh::weights, naming these bones by index
	struct Skin
	{
		u32                   geometry = Node::kNoIndex;
		std::vector<SkinBone> bones;
		i64                   sourceId = 0;
	};

	struct Lookups : PolygonMeshLookups
	{
		std::vector<u32> triangleToNode;
	};

	std::vector<Node>        nodes;
	std::vector<PolygonMesh> geometries;

	// Note: Identity for OBJ, which has no axes or units
	Matrix44 fileToModel;

	// Note: Looked up by name before materialLibraries
	std::vector<MaterialData> materials;

	std::vector<std::string> materialLibraries;

	// Note: At most one skin per geometry
	std::vector<Skin>          skins;
	std::vector<AnimationClip> clips;

	// Note: The file's own, so keys land on whole frames
	double frameRate = 30.0;

	// Note: Kept so writing keeps everything the asset doesn't hold, like cameras. Null for anything else
	std::shared_ptr<const FbxDocument> sourceDocument;

	bool IsEmpty() const;

	// Note: Just fileToModel for an index out of range
	Matrix44 GetModelMatrix( u32 nodeIndex ) const;

	Matrix44 GetGeometryMatrix( u32 nodeIndex ) const;

	// Note: kNoIndex when none does
	u32 FindGeometryNode( u32 geometryIndex ) const;

	const Skin* FindSkin( u32 geometryIndex ) const;

	// Note: nullptr when it is in a library or nowhere
	const MaterialData* FindMaterial( std::string_view name ) const;

	u32 AddNode( const std::string& name, PolygonMesh geometry, u32 parent = Node::kNoIndex );

	u64 GetTriangleCount() const;
	u64 GetEdgeCount() const;

	// Note: One mesh per node, so mesh and node indices match
	void BuildModelData( ModelData& outData, Lookups* outLookups = nullptr ) const;

private:
	void AddVertexBones( u32 nodeIndex, const PolygonMesh& geometry, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelData& outData ) const;
};
