#pragma once

#include "polygonPrimitives.h"

#include <core/math/matrix.h>
#include <core/model/modelSource.h>
#include <core/model/polygonMesh.h>
#include <core/physics/colliderData.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

// The model that the editor works on. It is a ModelSource, plus what only the editor keeps for each mesh and the collider. Exporting only
// writes the ModelSource
struct EditableModelSource : ModelSource
{
	struct MeshState
	{
		bool bHidden = false;

		// Note: The sizes that make the geometry while the mesh is a primitive, like a parametric object of 3ds Max
		PrimitiveParameters primitive;
	};

	// Note: One for each mesh, in the same order
	std::vector<MeshState> meshStates;

	// Note: The collider for physics. Empty when the model has none
	ColliderData collider;

	// Note: The .clips with the clips of the model. Empty when they aren't in one yet
	std::string clipsName;

	EditableModelSource() = default;
	explicit EditableModelSource( ModelSource source );

	// Note: These change meshStates with the meshes, which the functions of ModelOperations don't do. AddMesh returns the new bone
	u32  AddMesh( std::string_view name, PolygonMesh geometry, const Matrix44& placement, const PrimitiveParameters& primitive = PrimitiveParameters() );
	bool DeleteBone( u32 bone );
	u32  SplitSubMesh( u32 meshIndex, u64 subMeshIndex );

	// Note: The collider has the names of its meshes and bones, so they are changed there too
	bool RenameBone( u32 bone, std::string_view name );

	// Note: Like ModelSource::SortBones, with the bodies of the collider
	std::vector<u32> SortBones();

	// Note: Transforms the whole model and its collider. Its primitives become plain meshes
	void Transform( const Matrix44& matrix );

	// Note: Turns the model half a turn around Y with the root matrix, so its bones and clips turn with it and don't change
	void TurnAround();

	// Note: Makes the mesh a plain one, so its sizes can't be changed anymore, like Convert to Editable Poly in 3ds Max. Every edit of the
	// geometry of a mesh does it
	// Note: Like ModelOperations::JoinMeshes. The target becomes a plain mesh
	u32 JoinMeshes( u32 target, const std::vector<u32>& others );

	void MakeEditable( u32 meshIndex );
	void MakeAllEditable();

	// Note: Makes the mesh again with other sizes, and keeps its material when it only has one. Returns false when the sizes aren't valid
	bool SetPrimitive( u32 meshIndex, const PrimitiveParameters& parameters );
};
