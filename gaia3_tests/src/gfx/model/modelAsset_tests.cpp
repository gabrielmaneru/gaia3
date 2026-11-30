#include "testHelpers.h"
#include "testSkinning.h"

#include <gfx/model/modelAsset.h>
#include <gfx/model/skeleton.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>

#include <array>
#include <string>
#include <vector>

namespace
{
PolygonMesh MakeTriangle( const std::string& slot = "" )
{
	PolygonMesh geometry;
	geometry.positions = { Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	geometry.normals   = { Vec3( 0.0f, 0.0f, 1.0f ) };
	geometry.vertices  = { PolygonVertex{ 0, PolygonVertex::kNoIndex, 0 }, PolygonVertex{ 1, PolygonVertex::kNoIndex, 0 }, PolygonVertex{ 2, PolygonVertex::kNoIndex, 0 } };
	geometry.polygons  = { Polygon{ 0, 3, slot } };
	return geometry;
}

Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

// Note: Bound where they are, so the rest pose moves nothing, file in half metres
ModelAsset MakeSkinnedTriangle()
{
	ModelAsset asset;
	asset.fileToModel                   = Matrix44( Vec4( 0.5f, 0.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.5f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 0.5f, 0.0f ), Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
	const u32 root                      = asset.AddNode( "root", MakeTriangle() );
	asset.nodes[root].transform         = Transform( Vec3( 1.0f, 2.0f, 3.0f ), QuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One );
	asset.nodes[root].geometryTransform = Transform( Vec3( 0.0f, 0.0f, 4.0f ), Quat(), Vec3::V_One );

	ModelAsset::Node bone;
	bone.name                        = "bone";
	bone.type                        = "LimbNode";
	bone.transformParts              = TransformParts();
	bone.transformParts->translation = Vec3( 0.0f, 5.0f, 0.0f );
	bone.transform                   = Transform( Vec3( 0.0f, 5.0f, 0.0f ), Quat(), Vec3::V_One );
	asset.nodes.push_back( bone );

	const Matrix44   modelToFile = asset.fileToModel.Inverse();
	ModelAsset::Skin skin;
	skin.geometry           = asset.nodes[root].geometry;
	const Matrix44 boneBind = modelToFile * asset.GetModelMatrix( 1 );
	skin.bones.push_back( ModelAsset::SkinBone{ 1, boneBind.Inverse() * modelToFile * asset.GetModelMatrix( root ), boneBind } );
	asset.skins.push_back( skin );
	asset.geometries[0].weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } } };

	AnimationClip::Channel channel;
	channel.node         = 1;
	channel.property     = "Lcl Translation";
	channel.defaultValue = Vec3( 0.0f, 5.0f, 0.0f );
	channel.curves[0]    = AnimationClip::Curve{ 0.0f, { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kLinear }, AnimationClip::Key{ AnimationClip::kTicksPerSecond, 1.0f, AnimationClip::Key::kLinear } } };

	AnimationClip clip;
	clip.name = "slide";
	clip.stop = AnimationClip::kTicksPerSecond;
	clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
	asset.clips.push_back( clip );
	return asset;
}

std::vector<Vec3> GetPosedPositions( const ModelData& data, const SkeletonPose& pose )
{
	std::vector<Vec3> positions;
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		Vec3 posed = Vec3::V_Zero;
		for( int i = 0; i < 4; ++i )
		{
			const float weight = i == 0 ? data.boneWeights[vertex].x : ( i == 1 ? data.boneWeights[vertex].y : ( i == 2 ? data.boneWeights[vertex].z : data.boneWeights[vertex].w ) );
			posed += Apply( pose.matrices[data.boneIndices[vertex][i]], data.positions[vertex] ) * Scalar( weight );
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
	EXPECT_EQ( asset.FindGeometryNode( 7 ), ModelAsset::Node::kNoIndex );
}

TEST( ModelAssetTests, AChildSitsInsideItsParent )
{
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
	ModelAsset asset;
	asset.AddNode( "triangle", MakeTriangle( "stone" ) );
	ModelAsset::Node group;
	group.name               = "group";
	group.transform.position = Vec3( 0.0f, 5.0f, 0.0f );
	asset.nodes.push_back( group );
	asset.AddNode( "moved", MakeTriangle( "wood" ), 1 );
	asset.materialLibraries = { "things.mtl" };

	ModelData           data;
	ModelAsset::Lookups lookups;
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
	EXPECT_TRUE( data.skeletonData.IsEmpty() );
	EXPECT_TRUE( data.boneIndices.empty() );
	EXPECT_TRUE( data.boneWeights.empty() );
}

TEST( ModelAssetTests, SkinnedModelsGetTheirNodesClipsAndAPaletteEntryPerBone )
{
	const ModelAsset asset = MakeSkinnedTriangle();

	ModelData data;
	asset.BuildModelData( data );
	ASSERT_EQ( data.skeletonData.GetBoneCount(), 2u );
	EXPECT_EQ( data.skeletonData.parents[1], SkeletonData::kNoParent );
	EXPECT_EQ( data.animationLib.boneParts.size(), 2u );
	EXPECT_EQ( data.animationLib.clips.size(), 1u );

	// Note: The root's own entry, then its skin's bone
	ASSERT_EQ( data.palette.entries.size(), 2u );
	EXPECT_EQ( data.palette.entries[0].bone, 0u );
	EXPECT_EQ( data.palette.entries[1].bone, 1u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );
	ASSERT_EQ( data.boneWeights.size(), data.positions.size() );
	EXPECT_EQ( data.boneIndices[0][0], 1u );
	EXPECT_FLOAT_EQ( data.boneWeights[0].x, 1.0f );
}

TEST( ModelAssetTests, ANodeWithoutFbxPartsCanStillBeAnimated )
{
	ModelAsset asset = MakeSkinnedTriangle();
	asset.nodes[1].transformParts.reset();

	ModelData data;
	asset.BuildModelData( data );
	ASSERT_EQ( data.animationLib.boneParts.size(), 2u );
	EXPECT_TRUE( IsClose( data.animationLib.boneParts[1].translation, Vec3( 0.0f, 5.0f, 0.0f ), 1e-5f ) );

	Skeleton skeleton;
	data.animationLib.Sample( &data.animationLib.clips[0], 1.0, data.skeletonData, skeleton );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( 1 ), Vec3( 1.0f, 5.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelAssetTests, TheRestPoseLeavesEveryVertexWhereItIs )
{
	const ModelAsset asset = MakeSkinnedTriangle();
	ModelData        data;
	asset.BuildModelData( data );

	Skeleton     skeleton;
	SkeletonPose pose;
	data.animationLib.Sample( nullptr, 0.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	pose = BuildTestPose( skeleton, data.palette );

	const std::vector<Vec3> posed = GetPosedPositions( data, pose );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelAssetTests, AMovingBoneMovesTheVerticesItWeighs )
{
	// Note: 1 along X in the file is half a metre in the model
	const ModelAsset asset = MakeSkinnedTriangle();
	ModelData        data;
	asset.BuildModelData( data );

	Skeleton     skeleton;
	SkeletonPose pose;
	data.animationLib.Sample( &data.animationLib.clips[0], 1.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	pose = BuildTestPose( skeleton, data.palette );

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
		ModelAsset::Node bone;
		bone.name = "extra";
		asset.nodes.push_back( bone );
		asset.skins[0].bones.push_back( ModelAsset::SkinBone{ static_cast<u32>( asset.nodes.size() - 1 ) } );
	}

	asset.geometries[0].weights = { { VertexWeight{ 0, 0.1f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 2, 0.3f }, VertexWeight{ 3, 0.4f }, VertexWeight{ 4, 0.5f } }, {}, { VertexWeight{ 2, 0.5f } } };

	ModelData           data;
	ModelAsset::Lookups lookups;
	asset.BuildModelData( data, &lookups );
	ASSERT_EQ( data.palette.entries.size(), 6u );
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
