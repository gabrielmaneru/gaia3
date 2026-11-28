#include "modelAsset.h"

#include <gfx/model/fbxDocument.h>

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

bool ModelAsset::IsEmpty() const
{
	for( const ModelNode& node : nodes )
	{
		if( node.geometry < geometries.size() && !geometries[node.geometry].polygons.empty() )
			return false;
	}
	return true;
}

Matrix44 ModelAsset::GetModelMatrix( u32 nodeIndex ) const
{
	// Note: Parents first, so each parent's transform wraps its children's. The step limit stops a broken parent loop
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
	return ModelNode::kNoIndex;
}

u32 ModelAsset::AddNode( const std::string& name, PolygonMesh geometry, u32 parent )
{
	ModelNode node;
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

void ModelAsset::BuildModelData( ModelData& outData, ModelAssetLookups* outLookups ) const
{
	outData                   = ModelData();
	outData.materialLibraries = materialLibraries;
	outData.materials         = materials;
	if( outLookups != nullptr )
	{
		*outLookups = ModelAssetLookups();
	}

	static const PolygonMesh kNoGeometry;
	for( u32 nodeIndex = 0; nodeIndex < nodes.size(); ++nodeIndex )
	{
		const ModelNode&   node     = nodes[nodeIndex];
		const PolygonMesh& geometry = node.geometry < geometries.size() ? geometries[node.geometry] : kNoGeometry;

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

		// Note: The triangles this node just added are its own
		if( outLookups != nullptr )
		{
			outLookups->triangleToNode.resize( outLookups->triangleToPolygon.size(), nodeIndex );
		}
	}
}
