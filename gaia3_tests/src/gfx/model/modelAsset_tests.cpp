#include "testHelpers.h"
#include "testSkinning.h"

#include <gfx/model/modelAsset.h>
#include <gfx/model/skeleton.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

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

AnimationClip MakeSlide( u32 bone, const Vec3& rest )
{
	AnimationClip::Channel channel;
	channel.bone         = bone;
	channel.target       = AnimationClip::Target::Position;
	channel.defaultValue = rest;
	channel.curves[0]    = AnimationClip::Curve{ rest.x, { AnimationClip::Key{ 0, rest.x, AnimationClip::Key::kLinear }, AnimationClip::Key{ AnimationClip::kTicksPerSecond, rest.x + 1.0f, AnimationClip::Key::kLinear } } };

	AnimationClip clip;
	clip.name = "slide";
	clip.stop = AnimationClip::kTicksPerSecond;
	clip.layers.push_back( AnimationClip::Layer{ "base", { channel } } );
	return clip;
}

// Note: Bound where they are, so the rest pose moves nothing, the file in half meters. The clip slides the bone 1 along X
ModelAsset MakeSkinnedTriangle()
{
	ModelAsset asset;
	asset.skeleton.rootMatrix                = Matrix44( Vec4( 0.5f, 0.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.5f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 0.5f, 0.0f ), Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
	const u32 mesh                           = asset.AddMesh( "root", MakeTriangle() );
	asset.skeleton.bones[0].defaultTransform = ScaledTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One );
	const u32 bone                           = asset.AddBone( "bone", ModelAsset::kNoIndex, ScaledTransform( Vec3( 0.0f, 5.0f, 0.0f ), Quat(), Vec3::V_One ), true );

	const Matrix44 modelToFile = Inverse( asset.skeleton.rootMatrix );
	const Matrix44 boneBind    = modelToFile * asset.GetBoneMatrix( bone );
	asset.meshes[mesh].skin.bones.push_back( ModelAsset::SkinBone{ bone, Inverse( boneBind ) * modelToFile * asset.GetMeshMatrix( mesh ), boneBind } );
	asset.meshes[mesh].geometry.weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } } };

	asset.animationLib.clips.push_back( MakeSlide( bone, Vec3( 0.0f, 5.0f, 0.0f ) ) );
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
			posed += TransformPoint( pose.matrices[data.boneIndices[vertex][i]], data.positions[vertex] ) * Scalar( data.boneWeights[vertex][i] );
		}
		positions.push_back( posed );
	}
	return positions;
}

std::vector<Vec3> PoseAt( const ModelData& data, const AnimationClip* clip, double seconds )
{
	Skeleton skeleton;
	data.animationLib.Sample( clip, seconds, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	return GetPosedPositions( data, BuildTestPose( skeleton, data.palette ) );
}
} // namespace

TEST( ModelAssetTests, ANewAssetIsEmpty )
{
	ModelAsset asset;
	EXPECT_TRUE( asset.IsEmpty() );

	asset.AddBone( "group", ModelAsset::kNoIndex, ScaledTransform() );
	EXPECT_TRUE( asset.IsEmpty() );

	asset.AddMesh( "triangle", MakeTriangle() );
	EXPECT_FALSE( asset.IsEmpty() );
	EXPECT_EQ( asset.GetTriangleCount(), 1u );
	EXPECT_EQ( asset.GetEdgeCount(), 3u );
}

TEST( ModelAssetTests, AddingAMeshPutsItOnABoneOfItsOwn )
{
	ModelAsset asset;
	const u32  group = asset.AddBone( "group", ModelAsset::kNoIndex, ScaledTransform(), false );
	const u32  mesh  = asset.AddMesh( "triangle", MakeTriangle(), group );

	EXPECT_EQ( mesh, 0u );
	ASSERT_EQ( asset.GetBoneCount(), 2u );
	ASSERT_EQ( asset.bones.size(), 2u );
	EXPECT_EQ( asset.meshes[mesh].bone, 1u );
	EXPECT_EQ( asset.skeleton.bones[1].parent, group );
	EXPECT_EQ( asset.skeleton.bones[1].name, "triangle" );
	EXPECT_FALSE( asset.bones[1].bJoint );
	EXPECT_EQ( asset.FindBone( "triangle" ), 1u );
	EXPECT_EQ( asset.FindBone( "missing" ), ModelAsset::kNoIndex );
}

TEST( ModelAssetTests, AChildSitsInsideItsParentUnderTheRoot )
{
	ModelAsset asset;
	asset.skeleton.rootMatrix = GetMatrix44FromScaledTransform( ScaledTransform( Vec3( 0.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) );
	const u32 parent          = asset.AddBone( "parent", ModelAsset::kNoIndex, ScaledTransform( Vec3( 10.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One ) );
	const u32 child           = asset.AddBone( "child", parent, ScaledTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );

	EXPECT_TRUE( IsClose( TransformPoint( asset.GetBoneMatrix( child ), Vec3::V_Zero ), Vec3( 20.0f, 0.0f, -2.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( asset.GetBoneMatrix( 99 ), Vec3( 1.0f, 2.0f, 3.0f ) ), Vec3( 2.0f, 4.0f, 6.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( TransformPoint( asset.GetMeshMatrix( 5 ), Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( ModelAssetTests, EveryMeshDrawsAsOneMeshWhereItsBoneIs )
{
	ModelAsset asset;
	asset.AddMesh( "triangle", MakeTriangle( "stone" ) );
	const u32 group = asset.AddBone( "group", ModelAsset::kNoIndex, ScaledTransform( Vec3( 0.0f, 5.0f, 0.0f ), Quat(), Vec3::V_One ) );
	asset.AddMesh( "moved", MakeTriangle( "wood" ), group );
	asset.materialLibraries = { "things.mtl" };

	ModelData           data;
	ModelAsset::Lookups lookups;
	asset.BuildModelData( data, &lookups );

	ASSERT_EQ( data.meshes.size(), 2u );
	EXPECT_EQ( data.meshes[1].name, "moved" );
	EXPECT_EQ( data.meshes[1].subMeshes[0].materialSlot, "wood" );
	EXPECT_EQ( data.materialLibraries, asset.materialLibraries );

	EXPECT_EQ( lookups.triangleToMesh, ( std::vector<u32>{ 0, 1 } ) );
	EXPECT_EQ( lookups.triangleToPolygon, ( std::vector<u32>{ 0, 0 } ) );
	EXPECT_TRUE( data.positions[data.indices[4]] == Vec3( 1.0f, 5.0f, 0.0f ) );
	EXPECT_TRUE( asset.meshes[1].geometry.positions[1] == Vec3( 1.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( lookups.vertexToPosition[data.indices[4]], 1u );
}

TEST( ModelAssetTests, NormalsTurnWithTheirBone )
{
	ModelAsset asset;
	asset.AddMesh( "turned", MakeTriangle() );
	asset.skeleton.bones[0].defaultTransform.rotation = GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) );

	ModelData data;
	asset.BuildModelData( data );

	EXPECT_TRUE( IsClose( data.normals[0], Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelAssetTests, ModelsNothingMovesGetNoSkeleton )
{
	ModelAsset asset;
	asset.AddMesh( "triangle", MakeTriangle() );

	ModelData data;
	asset.BuildModelData( data );
	EXPECT_TRUE( data.skeletonData.IsEmpty() );
	EXPECT_TRUE( data.palette.IsEmpty() );
	EXPECT_TRUE( data.boneIndices.empty() );
	EXPECT_TRUE( data.boneWeights.empty() );

	// Note: Unless the caller moves its bones
	asset.BuildModelData( data, nullptr, true );
	EXPECT_EQ( data.skeletonData.GetBoneCount(), 1u );
	EXPECT_EQ( data.boneWeights.size(), data.positions.size() );
}

TEST( ModelAssetTests, SkinnedModelsGetTheirSkeletonClipsAndAPaletteEntryPerBone )
{
	const ModelAsset asset = MakeSkinnedTriangle();

	ModelData data;
	asset.BuildModelData( data );
	ASSERT_EQ( data.skeletonData.GetBoneCount(), 2u );
	EXPECT_EQ( data.skeletonData.bones[1].parent, SkeletonData::kNoParent );
	EXPECT_EQ( data.animationLib.clips.size(), 1u );

	// Note: The mesh's own entry, then its skin's bone
	ASSERT_EQ( data.palette.entries.size(), 2u );
	EXPECT_EQ( data.palette.entries[0].bone, 0u );
	EXPECT_EQ( data.palette.entries[1].bone, 1u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );
	ASSERT_EQ( data.boneWeights.size(), data.positions.size() );
	EXPECT_EQ( data.boneIndices[0][0], 1u );
	EXPECT_FLOAT_EQ( data.boneWeights[0].x, 1.0f );
}

TEST( ModelAssetTests, TheRestPoseLeavesEveryVertexWhereItIs )
{
	ModelData data;
	MakeSkinnedTriangle().BuildModelData( data );

	const std::vector<Vec3> posed = PoseAt( data, nullptr, 0.0 );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelAssetTests, AMovingBoneMovesTheVerticesItWeighs )
{
	// Note: 1 along X in the file is half a meter in the model
	ModelData data;
	MakeSkinnedTriangle().BuildModelData( data );

	const std::vector<Vec3> posed = PoseAt( data, &data.animationLib.clips[0], 1.0 );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex] + Vec3( 0.5f, 0.0f, 0.0f ), 1e-4f ) ) << vertex;
	}
}

TEST( ModelAssetTests, AnAnimatedMeshWithoutASkinFollowsItsOwnBone )
{
	ModelAsset asset;
	asset.AddMesh( "triangle", MakeTriangle() );
	asset.skeleton.bones[0].defaultTransform.position = Vec3( 0.0f, 2.0f, 0.0f );
	asset.animationLib.clips.push_back( MakeSlide( 0, Vec3( 0.0f, 2.0f, 0.0f ) ) );

	ModelData data;
	asset.BuildModelData( data );
	ASSERT_EQ( data.palette.entries.size(), 1u );

	const std::vector<Vec3> posed = PoseAt( data, &data.animationLib.clips[0], 1.0 );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex] + Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) ) << vertex;
	}
}

TEST( ModelAssetTests, VerticesFollowTheirFourStrongestBonesWeighedToOne )
{
	ModelAsset asset = MakeSkinnedTriangle();
	for( int i = 0; i < 4; ++i )
	{
		asset.meshes[0].skin.bones.push_back( ModelAsset::SkinBone{ asset.AddBone( "extra", ModelAsset::kNoIndex, ScaledTransform(), true ) } );
	}

	asset.meshes[0].geometry.weights = { { VertexWeight{ 0, 0.1f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 2, 0.3f }, VertexWeight{ 3, 0.4f }, VertexWeight{ 4, 0.5f } }, {}, { VertexWeight{ 2, 0.5f } } };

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

TEST( ModelAssetTests, MaterialsAreFoundByName )
{
	ModelAsset   asset;
	MaterialData stone;
	stone.name = "stone";
	asset.materials.push_back( stone );
	EXPECT_EQ( asset.FindMaterial( "stone" ), &asset.materials[0] );
	EXPECT_EQ( asset.FindMaterial( "wood" ), nullptr );
}
