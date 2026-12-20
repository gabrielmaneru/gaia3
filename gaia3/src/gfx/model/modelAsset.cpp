#include "modelAsset.h"

#include <math/conversions.h>
#include <math/matrixTransforms.h>

#include <algorithm>
#include <array>

bool ModelAsset::HasSkins() const
{
	for( const Mesh& mesh : meshes )
	{
		if( !mesh.skin.IsEmpty() )
			return true;
	}
	return false;
}

bool ModelAsset::IsEmpty() const
{
	for( const Mesh& mesh : meshes )
	{
		if( !mesh.geometry.polygons.empty() )
			return false;
	}
	return true;
}

bool ModelAsset::Editor_HasJoints() const
{
	for( const BoneDetails& details : bones )
	{
		if( details.bJoint )
			return true;
	}
	return false;
}

Matrix44 ModelAsset::GetBoneMatrix( u32 bone ) const
{
	// Note: Parents first, the step limit stops a broken parent loop
	Matrix44 matrix;
	u64      steps = 0;
	while( bone < GetBoneCount() && steps++ <= GetBoneCount() )
	{
		matrix = GetMatrix44FromScaledTransform( skeleton.bones[bone].defaultTransform ) * matrix;
		bone   = skeleton.bones[bone].parent;
	}
	return skeleton.rootMatrix * matrix;
}

Matrix44 ModelAsset::GetMeshMatrix( u32 meshIndex ) const
{
	return meshIndex < meshes.size() ? GetBoneMatrix( meshes[meshIndex].bone ) : skeleton.rootMatrix;
}

u32 ModelAsset::FindBone( std::string_view name ) const
{
	for( u32 bone = 0; bone < GetBoneCount(); ++bone )
	{
		if( skeleton.bones[bone].name == name )
			return bone;
	}
	return kNoIndex;
}

const MaterialData* ModelAsset::FindMaterial( std::string_view name ) const
{
	for( const MaterialData& material : materials )
	{
		if( material.name == name )
			return &material;
	}
	return nullptr;
}

u32 ModelAsset::AddBone( const std::string& name, u32 parent, const ScaledTransform& transform, bool bJoint )
{
	skeleton.bones.push_back( BoneData{ name, parent, transform } );

	BoneDetails details;
	details.bJoint = bJoint;
	bones.push_back( details );
	return static_cast<u32>( GetBoneCount() - 1 );
}

u32 ModelAsset::AddMesh( const std::string& name, PolygonMesh geometry, u32 parent )
{
	Mesh mesh;
	mesh.name     = name;
	mesh.bone     = AddBone( name, parent, ScaledTransform() );
	mesh.geometry = std::move( geometry );
	meshes.push_back( std::move( mesh ) );
	return static_cast<u32>( meshes.size() - 1 );
}

u64 ModelAsset::GetTriangleCount() const
{
	u64 count = 0;
	for( const Mesh& mesh : meshes )
	{
		count += mesh.geometry.GetTriangleCount();
	}
	return count;
}

u64 ModelAsset::GetEdgeCount() const
{
	u64 count = 0;
	for( const Mesh& mesh : meshes )
	{
		count += mesh.geometry.GetEdges().size();
	}
	return count;
}

void ModelAsset::BuildModelData( ModelData& outData, Lookups* outLookups, bool bMovesBones ) const
{
	outData                   = ModelData();
	outData.materialLibraries = materialLibraries;
	outData.materials         = materials;
	if( outLookups != nullptr )
	{
		*outLookups = Lookups();
	}

	// Note: Only models something can move get a skeleton, they need to know where each vertex came from
	const bool bMoves = bMovesBones || !animationLib.IsEmpty() || HasSkins();
	Lookups    movingLookups;
	if( bMoves )
	{
		outData.skeletonData = skeleton;
		outData.animationLib = animationLib;
		if( outLookups == nullptr )
		{
			outLookups = &movingLookups;
		}
	}

	for( u32 meshIndex = 0; meshIndex < meshes.size(); ++meshIndex )
	{
		const Mesh& mesh        = meshes[meshIndex];
		const u64   firstVertex = outData.positions.size();

		// Note: A mesh on a bone at the model's origin needs no moved copy
		const Matrix44 matrix = GetMeshMatrix( meshIndex );
		if( matrix.IsIdentity() )
		{
			mesh.geometry.AppendModelData( outData, mesh.name, outLookups );
		}
		else
		{
			PolygonMesh moved = mesh.geometry;
			moved.Transform( matrix );
			moved.AppendModelData( outData, mesh.name, outLookups );
		}

		if( outLookups != nullptr )
		{
			outLookups->triangleToMesh.resize( outLookups->triangleToPolygon.size(), meshIndex );
		}

		if( bMoves && outData.positions.size() > firstVertex )
		{
			AddVertexBones( meshIndex, firstVertex, outLookups->vertexToPosition, outData );
		}
	}
}

void ModelAsset::AddVertexBones( u32 meshIndex, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelData& outData ) const
{
	// Note: Back into the mesh's bone's space, then into each skin bone's space as bound, which the bone moves from
	// Note: A bone scaled to nothing has its vertices squashed flat, where they stay
	const Mesh&    mesh       = meshes[meshIndex];
	const Matrix44 meshMatrix = GetMeshMatrix( meshIndex );
	const Matrix44 toMesh     = meshMatrix.IsInvertible() ? Inverse( meshMatrix ) : Matrix44();
	const u32      meshEntry  = static_cast<u32>( outData.palette.entries.size() );
	outData.palette.entries.push_back( { mesh.bone, toMesh } );

	const u32 firstBone = static_cast<u32>( outData.palette.entries.size() );
	for( const SkinBone& bone : mesh.skin.bones )
	{
		outData.palette.entries.push_back( { bone.bone, bone.meshBindMatrix * toMesh } );
	}

	const PolygonMesh& geometry = mesh.geometry;
	for( u64 vertex = firstVertex; vertex < outData.positions.size(); ++vertex )
	{
		// Note: The four strongest bones, weighed again to add up to 1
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

		// Note: A vertex no skin bone moves follows its mesh's bone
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

		outData.boneIndices.push_back( indices );
		outData.boneWeights.push_back( Vec4( boneWeight[0], boneWeight[1], boneWeight[2], boneWeight[3] ) );
	}
}
