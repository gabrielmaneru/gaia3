#include "modelSource.h"

#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>

#include <algorithm>
#include <array>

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
	for( u32 bone = 0; bone < GetBoneCount(); ++bone )
	{
		if( skeleton.bones[bone].name == name )
			return bone;
	}
	return kNoIndex;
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
	skeleton.bones.push_back( BoneData{ name, parent, transform } );

	BoneDetails details;
	details.bJoint = bJoint;
	bones.push_back( details );
	return static_cast<u32>( GetBoneCount() - 1 );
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
	const bool bMoves = bMovesBones || !animationLib.IsEmpty() || HasSkins();
	Lookups    movingLookups;
	if( bMoves )
	{
		outDefinition.skeletonData = skeleton;
		outDefinition.animationLib = animationLib;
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
