#include "testHelpers.h"

#include <gfx/model/modelAsset.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>

#include <string>
#include <vector>

namespace
{
// Note: One triangle over its own three positions, in the given material
PolygonMesh MakeTriangle( const std::string& slot = "" )
{
	PolygonMesh geometry;
	geometry.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	geometry.normals   = { Vec3( 0.0f, 0.0f, 1.0f ) };
	geometry.corners   = { PolygonCorner{ 0, PolygonCorner::kNoIndex, 0 }, PolygonCorner{ 1, PolygonCorner::kNoIndex, 0 }, PolygonCorner{ 2, PolygonCorner::kNoIndex, 0 } };
	geometry.polygons  = { Polygon{ 0, 3, slot } };
	return geometry;
}

Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}
} // namespace

TEST( ModelAssetTests, ANewAssetIsEmpty )
{
	ModelAsset asset;
	EXPECT_TRUE( asset.IsEmpty() );

	asset.AddNode( "triangle", MakeTriangle() );
	EXPECT_FALSE( asset.IsEmpty() );
	EXPECT_EQ( asset.GetTriangleCount(), 1u );
	EXPECT_EQ( asset.GetEdgeCount(), 3u );
}

TEST( ModelAssetTests, AddingANodeGivesItItsOwnGeometry )
{
	ModelAsset asset;
	const u32  first  = asset.AddNode( "first", MakeTriangle() );
	const u32  second = asset.AddNode( "second", MakeTriangle(), first );

	EXPECT_EQ( second, 1u );
	EXPECT_EQ( asset.nodes[second].parent, first );
	EXPECT_EQ( asset.nodes[second].geometry, 1u );
	EXPECT_EQ( asset.FindGeometryNode( 1 ), second );
	EXPECT_EQ( asset.FindGeometryNode( 7 ), ModelNode::kNoIndex );
}

TEST( ModelAssetTests, AChildSitsInsideItsParent )
{
	// Note: The parent turned a quarter around Y and moved 10 along X, the child moved 1 along X inside it
	ModelAsset asset;
	const u32  parent = asset.AddNode( "parent", MakeTriangle() );
	const u32  child  = asset.AddNode( "child", MakeTriangle(), parent );

	asset.nodes[parent].transform         = Transform( Vec3( 10.0f, 0.0f, 0.0f ), QuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One );
	asset.nodes[child].transform.position = Vec3( 1.0f, 0.0f, 0.0f );

	EXPECT_TRUE( IsClose( Apply( asset.GetModelMatrix( child ), Vec3::V_Zero ), Vec3( 10.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( asset.GetModelMatrix( 99 ), Vec3( 1.0f, 2.0f, 3.0f ) ), Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
}

TEST( ModelAssetTests, EveryNodeDrawsAsOneMeshInTheModelsSpace )
{
	// Note: A group without a geometry still gets a mesh, so meshes and nodes line up. The triangle under it is moved
	// by it when drawn, its own positions stay
	ModelAsset asset;
	asset.AddNode( "triangle", MakeTriangle( "stone" ) );
	ModelNode group;
	group.name               = "group";
	group.transform.position = Vec3( 0.0f, 5.0f, 0.0f );
	asset.nodes.push_back( group );
	asset.AddNode( "moved", MakeTriangle( "wood" ), 1 );
	asset.materialLibraries = { "things.mtl" };

	ModelData         data;
	ModelAssetLookups lookups;
	asset.BuildModelData( data, &lookups );

	ASSERT_EQ( data.meshes.size(), 3u );
	EXPECT_EQ( data.meshes[1].name, "group" );
	EXPECT_TRUE( data.meshes[1].subMeshes.empty() );
	EXPECT_EQ( data.meshes[2].name, "moved" );
	EXPECT_EQ( data.meshes[2].subMeshes[0].materialSlot, "wood" );
	EXPECT_EQ( data.materialLibraries, asset.materialLibraries );

	EXPECT_EQ( lookups.triangleToNode, ( std::vector<u32>{ 0, 2 } ) );
	EXPECT_EQ( lookups.triangleToPolygon, ( std::vector<u32>{ 0, 0 } ) );
	EXPECT_TRUE( data.positions[data.indices[4]] == Vec3( 1.0f, 5.0f, 0.0f ) );
	EXPECT_TRUE( asset.geometries[1].positions[1] == Vec3( 1.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( lookups.vertexToPosition[data.indices[4]], 1u );
}

TEST( ModelAssetTests, NormalsTurnWithTheirNode )
{
	ModelAsset asset;
	asset.AddNode( "turned", MakeTriangle() );
	asset.nodes[0].transform.rotation = QuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) );

	ModelData data;
	asset.BuildModelData( data );

	EXPECT_TRUE( IsClose( data.normals[0], Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}
