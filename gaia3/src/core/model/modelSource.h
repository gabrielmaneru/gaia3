#pragma once

#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/model/animationClip.h>
#include <core/model/materialData.h>
#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/polygonMesh.h>
#include <core/model/skeletonData.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

// A whole model as a file holds it, every format reads into one and writes from one: a skeleton of bones,
// meshes that each move with a bone, their materials, and the clips that animate the bones
struct ModelSource
{
	static constexpr u32 kNoIndex = ~0u;

	// Note: What the file formats keep of a bone beside the skeleton's name, parent and transform
	struct BoneDetails
	{
		// Note: A joint is drawn and animated as a bone, the others only place what hangs from them, like a group
		bool bJoint = false;

		// Note: Like Blender's Deform, a joint without it, like a root under the feet, is left out of automatic weights
		bool Editor_bDeform = true;

		// Note: Where it was when skins were bound to it, below the root matrix
		bool     bBound = false;
		Matrix44 bindMatrix;
	};

	// Note: meshBindMatrix takes the mesh, in its own bone's space, into this bone's space as bound, boneBindMatrix is
	// this bone's place then, below the root matrix
	struct SkinBone
	{
		u32      bone = kNoIndex;
		Matrix44 meshBindMatrix;
		Matrix44 boneBindMatrix;
	};

	// Note: Each position's weights in the mesh's geometry name these bones by index
	struct Skin
	{
		std::vector<SkinBone> bones;

		bool IsEmpty() const { return bones.empty(); }
	};

	// Note: Its geometry is in its bone's space and moves with it, and with its skin's bones where it has one
	struct Mesh
	{
		std::string name;
		u32         bone = kNoIndex;
		PolygonMesh geometry;
		Skin        skin;
	};

	struct Lookups : PolygonMeshLookups
	{
		std::vector<u32> triangleToMesh;
	};

	SkeletonData skeleton;

	// Note: One per bone
	std::vector<BoneDetails> bones;

	std::vector<Mesh> meshes;

	// Note: Looked up by name before materialLibraries
	std::vector<MaterialData> materials;

	std::vector<std::string> materialLibraries;

	AnimationLibrary animationLib;

	bool IsEmpty() const;
	bool HasSkins() const;

	u64 GetBoneCount() const { return skeleton.GetBoneCount(); }

	// Note: A bone's default place in the model, just the root matrix for an index out of range
	Matrix44 GetBoneMatrix( u32 bone ) const;

	// Note: Where a mesh's geometry is drawn at rest
	Matrix44 GetMeshMatrix( u32 meshIndex ) const;

	// Note: kNoIndex when none is
	u32 FindBone( std::string_view name ) const;

	// Note: nullptr when it is in a library or nowhere
	const MaterialData* FindMaterial( std::string_view name ) const;

	u32 AddBone( const std::string& name, u32 parent, const ScaledTransform& transform, bool bJoint = false );

	// Note: On a bone of its own under parent, returns the mesh's index
	u32 AddMesh( const std::string& name, PolygonMesh geometry, u32 parent = kNoIndex );

	// Note: One ModelDrawData mesh per mesh, so their indices match
	// Note: Without clips or skins it gets no skeleton, unless something else moves its bones
	void Build( ModelDefinition& outDefinition, ModelDrawData& outDrawData, Lookups* outLookups = nullptr, bool bMovesBones = false ) const;

private:
	void AddVertexBones( u32 meshIndex, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelDefinition& outDefinition, ModelDrawData& outDrawData ) const;
};
