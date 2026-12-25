#include "editableModelSource.h"

#include <core/math/matrixTransforms.h>
#include <core/utils/containers.h>

#include "bodyOperations.h"
#include "modelOperations.h"

#include <string>
#include <utility>

EditableModelSource::EditableModelSource( ModelSource source )
    : ModelSource( std::move( source ) ), meshStates( meshes.size() )
{
}

u32 EditableModelSource::AddMesh( std::string_view name, PolygonMesh geometry, const Matrix44& placement, const PrimitiveParameters& primitive )
{
	const u32 bone = ModelOperations::AddMesh( *this, name, std::move( geometry ), placement );
	if( bone != kNoIndex )
	{
		meshStates.push_back( MeshState{ false, primitive } );
	}
	return bone;
}

bool EditableModelSource::DeleteBone( u32 bone )
{
	// Note: The meshes on the bone are deleted with it, and the others keep their order
	std::vector<MeshState> kept;
	for( u64 meshIndex = 0; meshIndex < meshes.size(); ++meshIndex )
	{
		if( meshes[meshIndex].bone != bone )
		{
			kept.push_back( meshStates[meshIndex] );
		}
	}
	if( !ModelOperations::DeleteBone( *this, bone ) )
		return false;

	meshStates = std::move( kept );
	BodyOperations::FindBones( collider, *this );
	return true;
}

u32 EditableModelSource::SplitSubMesh( u32 meshIndex, u64 subMeshIndex )
{
	const u32 bone = ModelOperations::SplitSubMesh( *this, meshIndex, subMeshIndex );
	if( bone != kNoIndex )
	{
		MakeEditable( meshIndex );
		meshStates.push_back( MeshState{ meshStates[meshIndex].bHidden, PrimitiveParameters() } );
	}
	return bone;
}

bool EditableModelSource::RenameBone( u32 bone, std::string_view name )
{
	std::vector<std::string> before;
	for( const Mesh& mesh : meshes )
	{
		before.push_back( mesh.name );
	}
	if( !ModelOperations::RenameBone( *this, bone, name ) )
		return false;

	for( ColliderBody& body : collider.bodies )
	{
		body.Editor_boneLabel = body.bone == bone ? skeleton.bones[bone].name : body.Editor_boneLabel;
		for( ColliderShape& shape : body.shapes )
		{
			for( std::string& name : shape.Editor_settings.meshes )
			{
				const int mesh = IndexOf( before, name );
				name           = mesh >= 0 ? meshes[mesh].name : name;
			}
		}
	}
	return true;
}

std::vector<u32> EditableModelSource::SortBones()
{
	const std::vector<u32> newIndex = ModelSource::SortBones();
	for( ColliderBody& body : collider.bodies )
	{
		body.bone = body.bone < newIndex.size() ? newIndex[body.bone] : body.bone;
	}
	return newIndex;
}

void EditableModelSource::Transform( const Matrix44& matrix )
{
	ModelOperations::Transform( *this, matrix );
	MakeAllEditable();
	BodyOperations::Transform( collider, matrix );
}

void EditableModelSource::TurnAround()
{
	// Note: Half a turn only changes the sign of two axes, so nothing is rounded
	const Matrix44 halfTurn = MakeScale( Vec3( -1.0f, 1.0f, -1.0f ) );
	skeleton.rootMatrix     = halfTurn * skeleton.rootMatrix;
	BodyOperations::Transform( collider, halfTurn );
}

u32 EditableModelSource::JoinMeshes( u32 target, const std::vector<u32>& others )
{
	// Note: The meshes that stay keep their order
	std::vector<MeshState> kept;
	for( u32 meshIndex = 0; meshIndex < meshes.size(); ++meshIndex )
	{
		if( meshIndex == target || !Contains( others, meshIndex ) )
		{
			kept.push_back( meshStates[meshIndex] );
		}
	}

	const u32 joined = ModelOperations::JoinMeshes( *this, target, others );
	if( joined == kNoIndex )
		return kNoIndex;

	meshStates = std::move( kept );
	BodyOperations::FindBones( collider, *this );
	MakeEditable( joined );
	return joined;
}

void EditableModelSource::MakeEditable( u32 meshIndex )
{
	if( meshIndex < meshStates.size() )
	{
		meshStates[meshIndex].primitive = PrimitiveParameters();
	}
}

void EditableModelSource::MakeAllEditable()
{
	for( MeshState& state : meshStates )
	{
		state.primitive = PrimitiveParameters();
	}
}

bool EditableModelSource::SetPrimitive( u32 meshIndex, const PrimitiveParameters& parameters )
{
	PolygonMesh geometry = PolygonPrimitives::Make( parameters );
	if( meshIndex >= meshes.size() || geometry.polygons.empty() )
		return false;

	// Note: Only a mesh with a single material can keep it, as the new shape has other faces
	PolygonMesh&                   current = meshes[meshIndex].geometry;
	const std::vector<std::string> slots   = current.GetMaterialSlots();
	if( slots.size() == 1 )
	{
		for( Polygon& polygon : geometry.polygons )
		{
			polygon.materialSlot = slots[0];
		}
	}
	current                         = std::move( geometry );
	meshStates[meshIndex].primitive = parameters;
	return true;
}
