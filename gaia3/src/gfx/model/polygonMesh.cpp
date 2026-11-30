#include "polygonMesh.h"

#include <math/mathHelpers.h>

#include <algorithm>
#include <cmath>

#include <unordered_map>
#include <unordered_set>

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

std::vector<PolygonEdge> PolygonMesh::GetEdges() const
{
	std::vector<PolygonEdge> edges;
	std::unordered_set<u64>  seen;
	for( const Polygon& polygon : polygons )
	{
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32 from = vertices[polygon.firstVertex + i].position;
			const u32 to   = vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;

			// Note: A polygon that repeats a position has a side of no length
			if( from == to )
				continue;

			const PolygonEdge edge{ Min( from, to ), Max( from, to ) };
			if( seen.insert( ( static_cast<u64>( edge.a ) << 32 ) | edge.b ).second )
			{
				edges.push_back( edge );
			}
		}
	}
	return edges;
}

u64 PolygonMesh::GetTriangleCount() const
{
	u64 count = 0;
	for( const Polygon& polygon : polygons )
	{
		count += polygon.vertexCount >= 3 ? polygon.vertexCount - 2 : 0;
	}
	return count;
}

std::vector<std::string> PolygonMesh::GetMaterialSlots() const
{
	std::vector<std::string> slots;
	for( const Polygon& polygon : polygons )
	{
		if( std::find( slots.begin(), slots.end(), polygon.materialSlot ) == slots.end() )
		{
			slots.push_back( polygon.materialSlot );
		}
	}
	return slots;
}

void PolygonMesh::Transform( const Matrix44& transform )
{
	const Matrix33 linear( Vec3( transform.col[0] ), Vec3( transform.col[1] ), Vec3( transform.col[2] ) );
	const float    determinant = linear.Determinant();

	for( Vec3& position : positions )
	{
		position = Vec3( transform * Vec4( position, 1.0f ) );
	}

	// Note: A flattening transform has no inverse, the normals are left as they were
	if( fabsf( determinant ) > 1e-12f )
	{
		// Note: The inverse transpose, the inverse's rows used as columns
		const Matrix33 inverse = linear.Inverse();
		const Matrix33 normalMatrix( inverse.GetRow( 0 ), inverse.GetRow( 1 ), inverse.GetRow( 2 ) );
		for( Vec3& normal : normals )
		{
			const Vec3 turned = normalMatrix * normal;
			normal            = turned.LengthSq() > 1e-20f ? turned.Normalized() : normal;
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

void PolygonMesh::AppendModelData( ModelData& outData, const std::string& meshName, PolygonMeshLookups* outLookups ) const
{
	const std::vector<std::string> slots = GetMaterialSlots();
	std::vector<std::vector<u32>>  polygonsBySlot( slots.size() );
	for( u32 polygonIndex = 0; polygonIndex < polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = polygons[polygonIndex];
		if( polygon.vertexCount < 3 )
			continue;

		const u64 slot = std::find( slots.begin(), slots.end(), polygon.materialSlot ) - slots.begin();
		polygonsBySlot[slot].push_back( polygonIndex );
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

void PolygonMesh::BuildModelData( ModelData& outData, PolygonMeshLookups* outLookups ) const
{
	outData = ModelData();
	if( outLookups != nullptr )
	{
		*outLookups = PolygonMeshLookups();
	}
	AppendModelData( outData, "", outLookups );
}
