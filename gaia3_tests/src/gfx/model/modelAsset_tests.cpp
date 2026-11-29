#include "testHelpers.h"

#include <gfx/model/modelAsset.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>

#include <array>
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

// Note: A triangle under a turned and moved root, in a file in half metres, with a geometric offset, skinned to one bone
// placed elsewhere. Both were bound where they are, so the rest pose moves nothing. The bone's translation is animated
// along X, from 0 to 1 over a second
ModelAsset MakeSkinnedTriangle()
{
	ModelAsset asset;
	asset.fileToModel                      = Matrix44( Vec4( 0.5f, 0.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.5f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 0.5f, 0.0f ), Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
	const u32 root                         = asset.AddNode( "root", MakeTriangle() );
	asset.nodes[root].transform            = Transform( Vec3( 1.0f, 2.0f, 3.0f ), QuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One );
	asset.nodes[root].geometryTransform    = Transform( Vec3( 0.0f, 0.0f, 4.0f ), Quat(), Vec3::V_One );

	ModelNode bone;
	bone.name                        = "bone";
	bone.type                        = "LimbNode";
	bone.transformParts              = TransformParts();
	bone.transformParts->translation = Vec3( 0.0f, 5.0f, 0.0f );
	bone.transform                   = Transform( Vec3( 0.0f, 5.0f, 0.0f ), Quat(), Vec3::V_One );
	asset.nodes.push_back( bone );

	const Matrix44 modelToFile = asset.fileToModel.Inverse();
	ModelSkin      skin;
	skin.geometry = asset.nodes[root].geometry;
	const Matrix44 boneBind    = modelToFile * asset.GetModelMatrix( 1 );
	skin.bones.push_back( SkinBone{ 1, boneBind.Inverse() * modelToFile * asset.GetModelMatrix( root ), boneBind } );
	asset.skins.push_back( skin );
	asset.geometries[0].weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } } };

	AnimationChannel channel;
	channel.node         = 1;
	channel.property     = "Lcl Translation";
	channel.defaultValue = Vec3( 0.0f, 5.0f, 0.0f );
	channel.curves[0]    = AnimationCurve{ 0.0f, { AnimationKey{ 0, 0.0f, AnimationKey::kLinear }, AnimationKey{ AnimationClip::kTicksPerSecond, 1.0f, AnimationKey::kLinear } } };

	AnimationClip clip;
	clip.name = "slide";
	clip.stop = AnimationClip::kTicksPerSecond;
	clip.layers.push_back( AnimationLayer{ "base", { channel } } );
	asset.clips.push_back( clip );
	return asset;
}

// Note: Where each vertex of data is drawn in pose
std::vector<Vec3> GetPosedPositions( const ModelData& data, const std::vector<Matrix44>& pose )
{
	std::vector<Vec3> positions;
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		Vec3 posed = Vec3::V_Zero;
		for( int i = 0; i < 4; ++i )
		{
			const float weight = i == 0 ? data.boneWeights[vertex].x : ( i == 1 ? data.boneWeights[vertex].y : ( i == 2 ? data.boneWeights[vertex].z : data.boneWeights[vertex].w ) );
			posed += Apply( pose[data.boneIndices[vertex][i]], data.positions[vertex] ) * Scalar( weight );
		}
		positions.push_back( posed );
	}
	return positions;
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

TEST( ModelAssetTests, ModelsNothingMovesGetNoSkeleton )
{
	ModelAsset asset;
	asset.AddNode( "triangle", MakeTriangle() );

	ModelData data;
	asset.BuildModelData( data );
	EXPECT_TRUE( data.skeleton.IsEmpty() );
	EXPECT_TRUE( data.boneIndices.empty() );
	EXPECT_TRUE( data.boneWeights.empty() );
}

TEST( ModelAssetTests, SkinnedModelsGetTheirNodesClipsAndAPaletteEntryPerBone )
{
	const ModelAsset asset = MakeSkinnedTriangle();

	ModelData data;
	asset.BuildModelData( data );
	ASSERT_EQ( data.skeleton.nodes.size(), 2u );
	EXPECT_EQ( data.skeleton.nodes[1].parent, ModelNode::kNoIndex );
	EXPECT_TRUE( data.skeleton.nodes[1].parts.has_value() );
	EXPECT_EQ( data.skeleton.clips.size(), 1u );

	// Note: The root's own entry, then its skin's bone
	ASSERT_EQ( data.skeleton.palette.size(), 2u );
	EXPECT_EQ( data.skeleton.palette[0].node, 0u );
	EXPECT_EQ( data.skeleton.palette[1].node, 1u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );
	ASSERT_EQ( data.boneWeights.size(), data.positions.size() );
	EXPECT_EQ( data.boneIndices[0][0], 1u );
	EXPECT_FLOAT_EQ( data.boneWeights[0].x, 1.0f );
}

TEST( ModelAssetTests, TheRestPoseLeavesEveryVertexWhereItIs )
{
	const ModelAsset asset = MakeSkinnedTriangle();
	ModelData        data;
	asset.BuildModelData( data );

	std::vector<Matrix44> matrices;
	std::vector<Matrix44> pose;
	data.skeleton.EvaluateNodes( nullptr, 0.0, matrices );
	data.skeleton.BuildPalette( matrices, pose );

	const std::vector<Vec3> posed = GetPosedPositions( data, pose );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelAssetTests, AMovingBoneMovesTheVerticesItWeighs )
{
	// Note: The bone moves 1 along X in the file, half a metre in the model
	const ModelAsset asset = MakeSkinnedTriangle();
	ModelData        data;
	asset.BuildModelData( data );

	std::vector<Matrix44> matrices;
	std::vector<Matrix44> pose;
	data.skeleton.EvaluateNodes( &data.skeleton.clips[0], 1.0, matrices );
	data.skeleton.BuildPalette( matrices, pose );

	const std::vector<Vec3> posed = GetPosedPositions( data, pose );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex] + Vec3( 0.5f, 0.0f, 0.0f ), 1e-4f ) ) << vertex;
	}
}

TEST( ModelAssetTests, VerticesFollowTheirFourStrongestBonesWeighedToOne )
{
	ModelAsset asset = MakeSkinnedTriangle();
	for( int i = 0; i < 4; ++i )
	{
		ModelNode bone;
		bone.name = "extra";
		asset.nodes.push_back( bone );
		asset.skins[0].bones.push_back( SkinBone{ static_cast<u32>( asset.nodes.size() - 1 ) } );
	}

	// Note: The first position has five bones, the second none, the third half a bone
	asset.geometries[0].weights = { { VertexWeight{ 0, 0.1f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 2, 0.3f }, VertexWeight{ 3, 0.4f }, VertexWeight{ 4, 0.5f } }, {}, { VertexWeight{ 2, 0.5f } } };

	ModelData         data;
	ModelAssetLookups lookups;
	asset.BuildModelData( data, &lookups );
	ASSERT_EQ( data.skeleton.palette.size(), 6u );
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		const std::array<u32, 4>& indices = data.boneIndices[vertex];
		const Vec4&               weights = data.boneWeights[vertex];
		switch( lookups.vertexToPosition[vertex] )
		{
		case 0:
			EXPECT_EQ( indices, ( std::array<u32, 4>{ 5, 4, 3, 2 } ) );
			EXPECT_TRUE( IsClose( weights, Vec4( 0.5f, 0.4f, 0.3f, 0.2f ) * Scalar( 1.0f / 1.4f ), 1e-6f ) );
			break;
		case 1:
			// Note: No bone, so it follows its node
			EXPECT_EQ( indices[0], 0u );
			EXPECT_TRUE( IsClose( weights, Vec4( 1.0f, 0.0f, 0.0f, 0.0f ), 1e-6f ) );
			break;
		default:
			EXPECT_EQ( indices[0], 3u );
			EXPECT_TRUE( IsClose( weights, Vec4( 1.0f, 0.0f, 0.0f, 0.0f ), 1e-6f ) );
			break;
		}
	}
}