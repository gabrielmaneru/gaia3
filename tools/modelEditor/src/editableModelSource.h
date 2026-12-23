#pragma once

#include "polygonPrimitives.h"

#include <core/math/matrix.h>
#include <core/model/modelSource.h>
#include <core/model/polygonMesh.h>
#include <core/physics/colliderData.h>
#include <core/system/types.h>

#include <string_view>
#include <vector>

// The Model Editor's working copy of a model, like a Blender or 3ds Max scene: the loaded ModelSource, edited, with
// what only the editor keeps for each mesh. Saving writes the ModelSource part
struct EditableModelSource : ModelSource
{
	struct MeshState
	{
		bool bHidden = false;

		// Note: Like 3ds Max's parametric objects, its sizes make its geometry until it is made editable
		PrimitiveParameters primitive;
	};

	// Note: One per mesh, in order
	std::vector<MeshState> meshStates;

	// Note: For physics, empty without one
	ColliderData collider;

	EditableModelSource() = default;
	explicit EditableModelSource( ModelSource source );

	// Note: These keep meshStates with the meshes, ModelOperations' own would leave them behind. AddMesh returns the bone
	u32  AddMesh( std::string_view name, PolygonMesh geometry, const Matrix44& placement, const PrimitiveParameters& primitive = PrimitiveParameters() );
	bool DeleteBone( u32 bone );
	u32  SplitSubMesh( u32 meshIndex, u64 subMeshIndex );

	// Note: The collider keeps following the meshes it is made from and the bones it moves, by their names
	bool RenameBone( u32 bone, std::string_view name );

	// Note: The whole model with its collider, its primitives plain meshes afterwards
	void Transform( const Matrix44& matrix );

	// Note: Half a turn around Y, with its bones and clips too. Nothing else changes, as all of them are below the root matrix
	void TurnAround();

	// Note: Like 3ds Max's Convert to Editable Poly, a primitive becomes a plain mesh its sizes no longer change. Every
	// edit of a mesh's geometry does it
	// Note: ModelOperations::JoinMeshes, the target a plain mesh afterwards
	u32 JoinMeshes( u32 target, const std::vector<u32>& others );

	void MakeEditable( u32 meshIndex );
	void MakeAllEditable();

	// Note: Makes the mesh again from parameters, keeping its material when it has one. False when they make nothing
	bool SetPrimitive( u32 meshIndex, const PrimitiveParameters& parameters );
};
