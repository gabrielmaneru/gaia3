#include "modelAsset.h"

#include <gfx/model/fbxDocument.h>

#include <algorithm>
#include <array>

namespace
{
bool IsIdentity( const Matrix44& matrix )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !( matrix.col[column] == Matrix44::V_Identity.col[column] ) )
			return false;
	}
	return true;
}
} // namespace

void ModelAsset::Node::SetTransform( const Transform& newTransform )
{
	transform = newTransform;
	if( transformParts.has_value() )
	{
		transformParts->SetFromTransform( newTransform );
	}
}

bool ModelAsset::IsEmpty() const
{
	for( const ModelAsset::Node& node : nodes )
	{
		if( node.geometry < geometries.size() && !geometries[node.geometry].polygons.empty() )
			return false;
	}
	return true;
}

Matrix44 ModelAsset::GetModelMatrix( u32 nodeIndex ) const
{
	// Note: Parents first, the step limit stops a broken parent loop
	Matrix44 matrix;
	u64      steps = 0;
	while( nodeIndex < nodes.size() && steps++ <= nodes.size() )
	{
		matrix    = nodes[nodeIndex].transform.ToMatrix44() * matrix;
		nodeIndex = nodes[nodeIndex].parent;
	}
	return fileToModel * matrix;
}

Matrix44 ModelAsset::GetGeometryMatrix( u32 nodeIndex ) const
{
	const Matrix44 model = GetModelMatrix( nodeIndex );
	return nodeIndex < nodes.size() ? model * nodes[nodeIndex].geometryTransform.ToMatrix44() : model;
}

const ModelAsset::Skin* ModelAsset::FindSkin( u32 geometryIndex ) const
{
	for( const ModelAsset::Skin& skin : skins )
	{
		if( skin.geometry == geometryIndex )
			return &skin;
	}
	return nullptr;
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

u32 ModelAsset::FindGeometryNode( u32 geometryIndex ) const
{
	for( u32 nodeIndex = 0; nodeIndex < nodes.size(); ++nodeIndex )
	{
		if( nodes[nodeIndex].geometry == geometryIndex )
			return nodeIndex;
	}
	return ModelAsset::Node::kNoIndex;
}

u32 ModelAsset::AddNode( const std::string& name, PolygonMesh geometry, u32 parent )
{
	ModelAsset::Node node;
	node.name     = name;
	node.parent   = parent;
	node.geometry = static_cast<u32>( geometries.size() );
	geometries.push_back( std::move( geometry ) );
	nodes.push_back( node );
	return static_cast<u32>( nodes.size() - 1 );
}

u64 ModelAsset::GetTriangleCount() const
{
	u64 count = 0;
	for( const PolygonMesh& geometry : geometries )
	{
		count += geometry.GetTriangleCount();
	}
	return count;
}

u64 ModelAsset::GetEdgeCount() const
{
	u64 count = 0;
	for( const PolygonMesh& geometry : geometries )
	{
		count += geometry.GetEdges().size();
	}
	return count;
}

void ModelAsset::BuildModelData( ModelData& outData, ModelAsset::Lookups* outLookups ) const
{
	outData                   = ModelData();
	outData.materialLibraries = materialLibraries;
	outData.materials         = materials;
	if( outLookups != nullptr )
	{
		*outLookups = ModelAsset::Lookups();
	}

	// Note: Only models something can move get a skeleton, they need to know where each vertex came from
	const bool bMoves = !skins.empty() || !clips.empty();
	Lookups    movingLookups;
	if( bMoves )
	{
		outData.skeletonData.rootMatrix = fileToModel;
		outData.animationLib.clips      = clips;
		for( const Node& node : nodes )
		{
			outData.skeletonData.defaultTransforms.push_back( node.transform );
			outData.skeletonData.parents.push_back( node.parent );

			// Note: A node that didn't come from FBX gets parts placing it the same, as Auto Key makes them
			TransformParts parts;
			if( node.transformParts.has_value() )
			{
				parts = *node.transformParts;
			}
			else
			{
				parts.SetFromTransform( node.transform );
			}
			outData.animationLib.boneParts.push_back( parts );
		}

		if( outLookups == nullptr )
		{
			outLookups = &movingLookups;
		}
	}

	static const PolygonMesh kNoGeometry;
	for( u32 nodeIndex = 0; nodeIndex < nodes.size(); ++nodeIndex )
	{
		const ModelAsset::Node& node        = nodes[nodeIndex];
		const PolygonMesh&      geometry    = node.geometry < geometries.size() ? geometries[node.geometry] : kNoGeometry;
		const u64               firstVertex = outData.positions.size();

		// Note: Most nodes sit where their geometry is, only the others need a moved copy
		const Matrix44 matrix = GetGeometryMatrix( nodeIndex );
		if( IsIdentity( matrix ) )
		{
			geometry.AppendModelData( outData, node.name, outLookups );
		}
		else
		{
			PolygonMesh moved = geometry;
			moved.Transform( matrix );
			moved.AppendModelData( outData, node.name, outLookups );
		}

		if( outLookups != nullptr )
		{
			outLookups->triangleToNode.resize( outLookups->triangleToPolygon.size(), nodeIndex );
		}

		if( bMoves && outData.positions.size() > firstVertex )
		{
			AddVertexBones( nodeIndex, geometry, firstVertex, outLookups->vertexToPosition, outData );
		}
	}
}

void ModelAsset::AddVertexBones( u32 nodeIndex, const PolygonMesh& geometry, u64 firstVertex, const std::vector<u32>& vertexToPosition, ModelData& outData ) const
{
	// Note: Back into the node's space, then into the bone's space as bound, which the bone moves from
	// Note: A node scaled to nothing has its vertices squashed flat, where they stay
	const ModelAsset::Node& node           = nodes[nodeIndex];
	const Matrix44          geometryMatrix = GetGeometryMatrix( nodeIndex );
	const Matrix44          toGeometry     = geometryMatrix.IsInvertible() ? node.geometryTransform.ToMatrix44() * geometryMatrix.Inverse() : Matrix44();
	const u32               nodeEntry      = static_cast<u32>( outData.palette.entries.size() );
	outData.palette.entries.push_back( { nodeIndex, toGeometry } );

	const ModelAsset::Skin* skin      = FindSkin( node.geometry );
	const u32               firstBone = static_cast<u32>( outData.palette.entries.size() );
	if( skin != nullptr )
	{
		for( const ModelAsset::SkinBone& bone : skin->bones )
		{
			outData.palette.entries.push_back( { bone.node, bone.meshBindMatrix * toGeometry } );
		}
	}

	for( u64 vertex = firstVertex; vertex < outData.positions.size(); ++vertex )
	{
		// Note: The four strongest bones, weighed again to add up to 1
		std::vector<VertexWeight> weights;
		const u32                 position = vertex < vertexToPosition.size() ? vertexToPosition[vertex] : PolygonVertex::kNoIndex;
		if( skin != nullptr && position < geometry.weights.size() )
		{
			for( const VertexWeight& weight : geometry.weights[position] )
			{
				if( weight.bone < skin->bones.size() && weight.weight > 0.0f )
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

		// Note: A vertex no bone moves follows its node
		std::array<u32, 4> indices       = { nodeEntry, nodeEntry, nodeEntry, nodeEntry };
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
