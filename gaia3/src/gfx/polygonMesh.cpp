#include "polygonMesh.h"

#include <math/mathHelpers.h>

#include <unordered_map>
#include <unordered_set>

namespace
{
struct CornerHasher
{
	u64 operator()( const PolygonCorner& corner ) const
	{
		u64 hash = corner.position;
		hash     = hash * 31 + corner.uv;
		hash     = hash * 31 + corner.normal;
		return hash;
	}
};

struct CornerEqual
{
	bool operator()( const PolygonCorner& lhs, const PolygonCorner& rhs ) const
	{
		return lhs.position == rhs.position && lhs.uv == rhs.uv && lhs.normal == rhs.normal;
	}
};

// Note: The polygons of one mesh, grouped by material in the order each material first appears
struct MeshPolygons
{
	std::vector<std::string>      slotOrder;
	std::vector<std::vector<u32>> polygonsBySlot;
};
} // namespace

std::vector<PolygonEdge> PolygonMesh::GetEdges() const
{
	std::vector<PolygonEdge> edges;
	std::unordered_set<u64>  seen;
	for( const Polygon& polygon : polygons )
	{
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			const u32 from = corners[polygon.firstCorner + i].position;
			const u32 to   = corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position;

			// Note: A polygon that repeats a position has a side of no length, it isn't an edge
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
		count += polygon.cornerCount >= 3 ? polygon.cornerCount - 2 : 0;
	}
	return count;
}

void PolygonMesh::BuildModelData( ModelData& outData, PolygonMeshLookups* outLookups ) const
{
	outData                   = ModelData();
	outData.materialLibraries = materialLibraries;
	if( outLookups != nullptr )
	{
		*outLookups = PolygonMeshLookups();
	}

	std::vector<MeshPolygons> meshes( meshNames.size() );
	for( u32 polygonIndex = 0; polygonIndex < polygons.size(); ++polygonIndex )
	{
		const Polygon& polygon = polygons[polygonIndex];
		if( polygon.mesh >= meshes.size() || polygon.cornerCount < 3 )
			continue;

		MeshPolygons& mesh = meshes[polygon.mesh];
		u64           slot = 0;
		while( slot < mesh.slotOrder.size() && mesh.slotOrder[slot] != polygon.materialSlot )
		{
			++slot;
		}
		if( slot == mesh.slotOrder.size() )
		{
			mesh.slotOrder.push_back( polygon.materialSlot );
			mesh.polygonsBySlot.emplace_back();
		}
		mesh.polygonsBySlot[slot].push_back( polygonIndex );
	}

	std::unordered_map<PolygonCorner, u32, CornerHasher, CornerEqual> vertexLookup;
	auto addVertex = [&]( const PolygonCorner& corner ) {
		const auto [lookupIt, bInserted] = vertexLookup.try_emplace( corner, static_cast<u32>( outData.positions.size() ) );
		if( bInserted )
		{
			outData.positions.push_back( positions[corner.position] );
			outData.uvs.push_back( corner.uv != PolygonCorner::kNoIndex ? uvs[corner.uv] : Vec2() );
			outData.normals.push_back( corner.normal != PolygonCorner::kNoIndex ? normals[corner.normal] : Vec3() );
			if( outLookups != nullptr )
			{
				outLookups->vertexToPosition.push_back( corner.position );
			}
		}
		outData.indices.push_back( lookupIt->second );
	};

	for( u64 meshIndex = 0; meshIndex < meshes.size(); ++meshIndex )
	{
		const MeshPolygons& mesh = meshes[meshIndex];
		if( mesh.slotOrder.empty() )
			continue;

		MeshData meshData;
		meshData.name = meshNames[meshIndex];

		for( u64 slot = 0; slot < mesh.slotOrder.size(); ++slot )
		{
			SubMeshData subMesh;
			subMesh.indexOffset  = static_cast<u32>( outData.indices.size() );
			subMesh.materialSlot = mesh.slotOrder[slot];

			for( const u32 polygonIndex : mesh.polygonsBySlot[slot] )
			{
				const Polygon& polygon = polygons[polygonIndex];
				for( u32 i = 1; i + 1 < polygon.cornerCount; ++i )
				{
					addVertex( corners[polygon.firstCorner] );
					addVertex( corners[polygon.firstCorner + i] );
					addVertex( corners[polygon.firstCorner + i + 1] );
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
}
