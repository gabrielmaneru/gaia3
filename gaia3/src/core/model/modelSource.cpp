#include "modelSource.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/system/log.h>

#include <algorithm>
#include <array>
#include <utility>

namespace
{
// Note: Returns the new index of each bone
std::vector<u32> SortBoneList( std::vector<BoneData>& bones )
{
	const u32                     count = static_cast<u32>( bones.size() );
	std::vector<std::vector<u32>> children( count );
	for( u32 i = 0; i < count; ++i )
	{
		if( bones[i].parent < count )
		{
			children[bones[i].parent].push_back( i );
		}
	}

	std::vector<BoneData> sorted;
	std::vector<u32>      newIndex( count, BoneData::kNoParent );
	const auto            addBranchFn = [&]( u32 root ) {
		std::vector<u32> pending = { root };
		while( !pending.empty() )
		{
			const u32 bone = pending.back();
			pending.pop_back();
			if( newIndex[bone] != BoneData::kNoParent )
				continue;

			// Note: The parent is already in its new place, except for the root
			newIndex[bone] = static_cast<u32>( sorted.size() );
			sorted.push_back( bones[bone] );
			sorted.back().end    = 0;
			sorted.back().parent = bone != root ? newIndex[bones[bone].parent] : BoneData::kNoParent;
			pending.insert( pending.end(), children[bone].rbegin(), children[bone].rend() );
		}
	};
	for( u32 i = 0; i < count; ++i )
	{
		if( bones[i].parent >= count )
		{
			addBranchFn( i );
		}
	}

	// Note: The ones left are in a loop of parents, or under one. The first of each loop loses its parent
	for( u32 i = 0; i < count; ++i )
	{
		if( newIndex[i] == BoneData::kNoParent )
		{
			addBranchFn( i );
		}
	}

	// Note: From the last to the first, so the end of a bone is known before its parent needs it
	for( u32 i = count; i-- > 0; )
	{
		sorted[i].end = Max( sorted[i].end, i + 1 );
		if( sorted[i].parent != BoneData::kNoParent )
		{
			sorted[sorted[i].parent].end = Max( sorted[sorted[i].parent].end, sorted[i].end );
		}
	}
	bones = std::move( sorted );
	return newIndex;
}
} // namespace

bool ModelSource::HasSkins() const
{
	for( const Mesh& mesh : meshes )
	{
		if( !mesh.skin.IsEmpty() )
			return true;
	}
	return false;
}

bool ModelSource::IsEmpty() const
{
	for( const Mesh& mesh : meshes )
	{
		if( !mesh.geometry.polygons.empty() )
			return false;
	}
	return true;
}

Matrix44 ModelSource::GetBoneMatrix( u32 bone ) const
{
	// Note: Multiplies all the parents. The limit of steps stops a broken loop of parents
	Matrix44 matrix;
	u64      steps = 0;
	while( bone < GetBoneCount() && steps++ <= GetBoneCount() )
	{
		matrix = GetMatrix44FromScaledTransform( skeleton.bones[bone].defaultTransform ) * matrix;
		bone   = skeleton.bones[bone].parent;
	}
	return skeleton.rootMatrix * matrix;
}

Matrix44 ModelSource::GetMeshMatrix( u32 meshIndex ) const
{
	return meshIndex < meshes.size() ? GetBoneMatrix( meshes[meshIndex].bone ) : skeleton.rootMatrix;
}

u32 ModelSource::FindBone( std::string_view name ) const
{
	return skeleton.FindBone( name );
}

SkeletonHierarchy ModelSource::GetHierarchy() const
{
	SkeletonHierarchy hierarchy;
	std::vector<u32>  newIndex( GetBoneCount(), SkeletonHierarchy::kNoBone );
	for( u32 bone = 0; bone < GetBoneCount(); ++bone )
	{
		// Note: Parents go first. A bone that is left out has the index of the one above it, so those under it go there
		const u32 parent      = skeleton.bones[bone].parent;
		const u32 aboveParent = parent < bone ? newIndex[parent] : SkeletonHierarchy::kNoBone;
		newIndex[bone]        = aboveParent;
		if( IsInSkeleton( bone ) )
		{
			newIndex[bone] = static_cast<u32>( hierarchy.bones.size() );
			hierarchy.bones.push_back( { skeleton.bones[bone].name, aboveParent } );
		}
	}
	return hierarchy;
}

bool ModelSource::IsInSkeleton( u32 bone ) const
{
	if( bone >= GetBoneCount() || bones[bone].Editor_bExtra )
		return false;

	return bones[bone].bJoint || std::none_of( bones.begin(), bones.end(), []( const BoneDetails& details ) { return details.bJoint && !details.Editor_bExtra; } );
}

const MaterialData* ModelSource::FindMaterial( std::string_view name ) const
{
	for( const MaterialData& material : materials )
	{
		if( material.name == name )
			return &material;
	}
	return nullptr;
}

u32 ModelSource::AddBone( const std::string& name, u32 parent, const ScaledTransform& transform, bool bJoint )
{
	const u32 bone = static_cast<u32>( GetBoneCount() );
	skeleton.bones.push_back( BoneData{ name, parent, transform, bone + 1 } );
	for( u32 above = parent; above < bone && skeleton.bones[above].end == bone; above = skeleton.bones[above].parent )
	{
		skeleton.bones[above].end = bone + 1;
	}

	BoneDetails details;
	details.bJoint = bJoint;
	bones.push_back( details );
	return bone;
}

u32 ModelSource::AddMesh( const std::string& name, PolygonMesh geometry, u32 parent )
{
	Mesh mesh;
	mesh.name     = name;
	mesh.bone     = AddBone( name, parent, ScaledTransform() );
	mesh.geometry = std::move( geometry );
	meshes.push_back( std::move( mesh ) );
	return static_cast<u32>( meshes.size() - 1 );
}

std::vector<u32> ModelSource::SortBones()
{
	const std::vector<u32>   newIndex = SortBoneList( skeleton.bones );
	std::vector<BoneDetails> details( bones.size() );
	for( size_t i = 0; i < bones.size(); ++i )
	{
		details[newIndex[i]] = bones[i];
	}
	bones = std::move( details );

	const auto remapFn = [&newIndex]( u32& bone ) { bone = bone < newIndex.size() ? newIndex[bone] : kNoIndex; };
	for( Mesh& mesh : meshes )
	{
		remapFn( mesh.bone );
		for( SkinBone& skinBone : mesh.skin.bones )
		{
			remapFn( skinBone.bone );
		}
	}
	for( AnimationClip& clip : animationLib.clips )
	{
		for( AnimationClip::Layer& layer : clip.layers )
		{
			for( AnimationClip::Channel& channel : layer.channels )
			{
				remapFn( channel.bone );
			}
		}
	}
	return newIndex;
}

void ModelSource::Build( ModelDefinition& outDefinition, ModelDrawData& outDrawData, Lookups* outLookups, bool bMovesBones ) const
{
	outDefinition                 = ModelDefinition();
	outDrawData                   = ModelDrawData();
	outDrawData.materialLibraries = materialLibraries;
	outDrawData.materials         = materials;
	if( outLookups != nullptr )
	{
		*outLookups = Lookups();
	}

	// Note: Only models that something can move get a skeleton, and those need to know where each vertex came from
	const bool bMoves = bMovesBones || !skeletonName.empty() || !animationLib.IsEmpty() || HasSkins();
	Lookups    movingLookups;
	if( bMoves )
	{
		// Note: SortBones has to be called after the last bone that was added out of order
		for( u32 bone = 0; bone < GetBoneCount(); ++bone )
		{
			GAIA_ASSERT( skeleton.bones[bone].parent < bone || skeleton.bones[bone].parent >= GetBoneCount() );
		}
		outDefinition.skeletonData = skeleton;
		outDefinition.dofData      = DofData( skeleton );
		outDefinition.skeletonName = skeletonName;
		if( outLookups == nullptr )
		{
			outLookups = &movingLookups;
		}
	}

	for( u32 meshIndex = 0; meshIndex < meshes.size(); ++meshIndex )
	{
		const Mesh& mesh        = meshes[meshIndex];
		const u64   firstVertex = outDrawData.positions.size();

		// Note: The geometry isn't copied when its bone is at the model's origin
		const Matrix44 matrix = GetMeshMatrix( meshIndex );
		if( matrix.IsIdentity() )
		{
			mesh.geometry.AppendDrawData( outDrawData, mesh.name, outLookups );
		}
		else
		{
			PolygonMesh moved = mesh.geometry;
			moved.Transform( matrix );
			moved.AppendDrawData( outDrawData, mesh.name, outLookups );
		}

		if( outLookups != nullptr )
		{
			outLookups->triangleToMesh.resize( outLookups->triangleToPolygon.size(), meshIndex );
		}

		if( bMoves && outDrawData.positions.size() > firstVertex )
		{
			AddVertexBones( meshIndex, firstVertex, outLookups->vertexToPosition, outDefinition, outDrawData );
		}
	}

	outDefinition.bounds = outDrawData.GetBoundingVolume();
	outDefinition.triangles.SetMesh( outDrawData.positions, outDrawData.indices );
}

void ModelSource::AddVertexBones( u32 meshIndex, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelDefinition& outDefinition, ModelDrawData& outDrawData ) const
{
	// Note: Takes the vertices to the space of the mesh's bone, and then to the space of each skin bone when it was bound. If the mesh's bone has
	// a scale of 0, the vertices stay where they are
	const Mesh&    mesh       = meshes[meshIndex];
	const Matrix44 meshMatrix = GetMeshMatrix( meshIndex );
	const Matrix44 toMesh     = meshMatrix.IsInvertible() ? Inverse( meshMatrix ) : Matrix44();
	const u32      meshEntry  = static_cast<u32>( outDefinition.palette.entries.size() );
	outDefinition.palette.entries.push_back( { mesh.bone, toMesh } );

	const u32 firstBone = static_cast<u32>( outDefinition.palette.entries.size() );
	for( const SkinBone& bone : mesh.skin.bones )
	{
		outDefinition.palette.entries.push_back( { bone.bone, bone.meshBindMatrix * toMesh } );
	}

	const PolygonMesh& geometry = mesh.geometry;
	for( u64 vertex = firstVertex; vertex < outDrawData.positions.size(); ++vertex )
	{
		// Note: Keeps the four largest weights, and makes them add up to 1
		std::vector<VertexWeight> weights;
		const u32                 position = vertex < vertexToPosition.size() ? vertexToPosition[vertex] : PolygonVertex::kNoIndex;
		if( position < geometry.weights.size() )
		{
			for( const VertexWeight& weight : geometry.weights[position] )
			{
				if( weight.bone < mesh.skin.bones.size() && weight.weight > 0.0f )
				{
					weights.push_back( weight );
				}
			}
		}
		std::stable_sort( weights.begin(), weights.end(), []( const VertexWeight& a, const VertexWeight& b ) { return a.weight > b.weight; } );
		if( weights.size() > 4 )
		{
			weights.resize( 4 );
		}

		float total = 0.0f;
		for( const VertexWeight& weight : weights )
		{
			total += weight.weight;
		}

		// Note: Vertices without weights follow the bone of the mesh
		std::array<u32, 4> indices       = { meshEntry, meshEntry, meshEntry, meshEntry };
		float              boneWeight[4] = { 1.0f, 0.0f, 0.0f, 0.0f };
		if( total > 0.0f )
		{
			for( u64 i = 0; i < weights.size(); ++i )
			{
				indices[i]    = firstBone + weights[i].bone;
				boneWeight[i] = weights[i].weight / total;
			}
			for( u64 i = weights.size(); i < 4; ++i )
			{
				boneWeight[i] = 0.0f;
			}
		}

		outDrawData.boneIndices.push_back( indices );
		outDrawData.boneWeights.push_back( Vec4( boneWeight[0], boneWeight[1], boneWeight[2], boneWeight[3] ) );
	}
}
