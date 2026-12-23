#include "polygonMesh.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <unordered_map>

namespace
{
struct VertexHasher
{
	u64 operator()( const PolygonVertex& vertex ) const
	{
		u64 hash = vertex.position;
		hash     = hash * 31 + vertex.uv;
		hash     = hash * 31 + vertex.normal;
		return hash;
	}
};

struct VertexEqual
{
	bool operator()( const PolygonVertex& lhs, const PolygonVertex& rhs ) const
	{
		return lhs.position == rhs.position && lhs.uv == rhs.uv && lhs.normal == rhs.normal;
	}
};

} // namespace

std::vector<std::string> PolygonMesh::GetMaterialSlots() const
{
	std::vector<std::string> slots;
	for( const Polygon& polygon : polygons )
	{
		if( !Contains( slots, polygon.materialSlot ) )
		{
			slots.push_back( polygon.materialSlot );
		}
	}
	return slots;
}

void PolygonMesh::Transform( const Matrix44& transform )
{
	const Matrix33 linear( transform );
	const float    determinant = linear.Determinant();

	for( Vec3& position : positions )
	{
		position = Vec3( transform * Vec4( position, 1.0f ) );
	}

	// Note: A flattening transform has no inverse, the normals are left as they were
	Matrix33 normalMatrix;
	if( GetNormalMatrix( transform, normalMatrix ) )
	{
		for( Vec3& normal : normals )
		{
			const Vec3 turned = NormalizeSafe( normalMatrix * normal );
			normal            = turned.IsZero() ? normal : turned;
		}
	}

	if( determinant < 0.0f )
	{
		for( const Polygon& polygon : polygons )
		{
			std::reverse( vertices.begin() + polygon.firstVertex, vertices.begin() + polygon.firstVertex + polygon.vertexCount );
		}
	}
}

void PolygonMesh::AppendDrawData( ModelDrawData& outData, const std::string& meshName, PolygonMeshLookups* outLookups ) const
{
	const std::vector<std::string> slots = GetMaterialSlots();
	std::vector<std::vector<u32>>  polygonsBySlot( slots.size() );
	for( u32 polygonIndex = 0; polygonIndex < polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = polygons[polygonIndex];
		if( polygon.vertexCount < 3 )
			continue;

		polygonsBySlot[IndexOf( slots, polygon.materialSlot )].push_back( polygonIndex );
	}

	std::unordered_map<PolygonVertex, u32, VertexHasher, VertexEqual> vertexLookup;
	auto                                                              addVertex = [&]( const PolygonVertex& vertex ) {
		const auto [lookupIt, bInserted] = vertexLookup.try_emplace( vertex, static_cast<u32>( outData.positions.size() ) );
		if( bInserted )
		{
			outData.positions.push_back( positions[vertex.position] );
			outData.uvs.push_back( vertex.uv != PolygonVertex::kNoIndex ? uvs[vertex.uv] : Vec2() );
			outData.normals.push_back( vertex.normal != PolygonVertex::kNoIndex ? normals[vertex.normal] : Vec3() );
			if( outLookups != nullptr )
			{
				outLookups->vertexToPosition.push_back( vertex.position );
			}
		}
		outData.indices.push_back( lookupIt->second );
	};

	// Note: A mesh even without polygons, so mesh and node indices line up
	MeshData meshData;
	meshData.name = meshName;
	for( u64 slot = 0; slot < slots.size(); ++slot )
	{
		if( polygonsBySlot[slot].empty() )
			continue;

		SubMeshData subMesh;
		subMesh.indexOffset  = static_cast<u32>( outData.indices.size() );
		subMesh.materialSlot = slots[slot];

		for( const u32 polygonIndex : polygonsBySlot[slot] )
		{
			const Polygon& polygon = polygons[polygonIndex];
			for( u32 i = 1; i + 1 < polygon.vertexCount; ++i )
			{
				addVertex( vertices[polygon.firstVertex] );
				addVertex( vertices[polygon.firstVertex + i] );
				addVertex( vertices[polygon.firstVertex + i + 1] );
				if( outLookups != nullptr )
				{
					outLookups->triangleToPolygon.push_back( polygonIndex );
				}
			}
		}

		subMesh.indexCount = static_cast<u32>( outData.indices.size() ) - subMesh.indexOffset;
		meshData.subMeshes.push_back( subMesh );
	}
	outData.meshes.push_back( meshData );
}

void PolygonMesh::BuildDrawData( ModelDrawData& outData, PolygonMeshLookups* outLookups ) const
{
	outData = ModelDrawData();
	if( outLookups != nullptr )
	{
		*outLookups = PolygonMeshLookups();
	}
	AppendDrawData( outData, "", outLookups );
}
