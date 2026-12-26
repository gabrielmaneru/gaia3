#pragma once

#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/model/animationClip.h>
#include <core/model/materialData.h>
#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/polygonMesh.h>
#include <core/model/skeletonAsset.h>
#include <core/model/skeletonData.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

// A whole model as in a file. Every format is read into it and written from it. It has the bones, the meshes that move with them, the
// materials and the animation clips
struct ModelSource
{
	static constexpr u32 kNoIndex = ~0u;

	// The data of a bone that the files keep, besides those of the skeleton
	struct BoneDetails
	{
		// Note: Joints are drawn and animated as bones. The others only place what is under them, like a group
		bool bJoint = false;

		// Note: Like Deform in Blender. Automatic weights skip a joint without it, like a root under the feet
		bool Editor_bDeform = true;

		// Note: The bone is only of this model, like the ones of a cape. Its .skel doesn't have it, so the shared clips don't move it
		bool Editor_bExtra = false;

		// Note: Where the bone was when the skins were bound, without the root matrix
		bool     bBound = false;
		Matrix44 bindMatrix;
	};

	// Note: boneBindMatrix is where the bone was when it was bound, without the root matrix. meshBindMatrix takes the mesh from the space of its
	// own bone to the space of this one at that moment
	struct SkinBone
	{
		u32      bone = kNoIndex;
		Matrix44 meshBindMatrix;
		Matrix44 boneBindMatrix;
	};

	// Note: The weights of the geometry have indices into these bones
	struct Skin
	{
		std::vector<SkinBone> bones;

		bool IsEmpty() const { return bones.empty(); }
	};

	// Note: The geometry is in the space of its bone and moves with it, or with the bones of its skin when it has one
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

	// Note: The asset with the bones that the model shares with others. Empty when its bones are only its own
	std::string skeletonName;

	// Note: One for each bone of the skeleton
	std::vector<BoneDetails> bones;

	std::vector<Mesh> meshes;

	// Note: Looked up before materialLibraries
	std::vector<MaterialData> materials;

	std::vector<std::string> materialLibraries;

	AnimationLibrary animationLib;

	bool IsEmpty() const;
	bool HasSkins() const;

	u64 GetBoneCount() const { return skeleton.GetBoneCount(); }

	// Note: Where the bone is in the model at rest. An index out of range gives the root matrix
	Matrix44 GetBoneMatrix( u32 bone ) const;

	// Note: Where the mesh is in the model at rest
	Matrix44 GetMeshMatrix( u32 meshIndex ) const;

	// Note: kNoIndex when no bone has that name
	u32 FindBone( std::string_view name ) const;

	// Note: The bones that a .skel has. They are the joints, as the others are only of this model, like the one of its mesh. A model without joints
	// gives all its bones, like a robot of rigid parts
	SkeletonHierarchy GetHierarchy() const;

	// Note: Whether GetHierarchy has the bone
	bool IsInSkeleton( u32 bone ) const;

	// Note: Null when the model doesn't have it, even if a library does
	const MaterialData* FindMaterial( std::string_view name ) const;

	// Note: Goes at the end of the list, so SortBones has to be called when its parent has other bones after it
	u32 AddBone( const std::string& name, u32 parent, const ScaledTransform& transform, bool bJoint = false );

	// Note: Makes a new bone for the mesh, under parent. Returns the index of the mesh
	u32 AddMesh( const std::string& name, PolygonMesh geometry, u32 parent = kNoIndex );

	// Note: Puts the bones in the order that SkeletonData needs, with everything that has their indices. Returns the new index of each one. A loop
	// of parents, as in a broken file, is cut
	std::vector<u32> SortBones();

	// Note: outDrawData has the same meshes in the same order. Without clips or skins there is no skeleton, unless bMovesBones says that something
	// else moves the bones
	void Build( ModelDefinition& outDefinition, ModelDrawData& outDrawData, Lookups* outLookups = nullptr, bool bMovesBones = false ) const;

private:
	void AddVertexBones( u32 meshIndex, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelDefinition& outDefinition, ModelDrawData& outDrawData ) const;
};
