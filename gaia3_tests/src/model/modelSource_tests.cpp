#include "testHelpers.h"
#include "testSkinning.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/modelSource.h>
#include <core/model/skeleton.h>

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

// Note: Bound in the rest pose, so at rest nothing moves. The units of the file are half meters, and the clip moves the bone 1 along X
ModelSource MakeSkinnedTriangle()
{
	ModelSource source;
	source.skeleton.rootMatrix                = Matrix44( Vec4( 0.5f, 0.0f, 0.0f, 0.0f ), Vec4( 0.0f, 0.5f, 0.0f, 0.0f ), Vec4( 0.0f, 0.0f, 0.5f, 0.0f ), Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
	const u32 mesh                            = source.AddMesh( "root", MakeTriangle() );
	source.skeleton.bones[0].defaultTransform = ScaledTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One );
	const u32 bone                            = source.AddBone( "bone", ModelSource::kNoIndex, ScaledTransform( Vec3( 0.0f, 5.0f, 0.0f ), Quat(), Vec3::V_One ), true );

	const Matrix44 modelToFile = Inverse( source.skeleton.rootMatrix );
	const Matrix44 boneBind    = modelToFile * source.GetBoneMatrix( bone );
	source.meshes[mesh].skin.bones.push_back( ModelSource::SkinBone{ bone, Inverse( boneBind ) * modelToFile * source.GetMeshMatrix( mesh ), boneBind } );
	source.meshes[mesh].geometry.weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 1.0f } } };

	source.animationLib.clips.push_back( MakeSlide( bone, Vec3( 0.0f, 5.0f, 0.0f ) ) );
	return source;
}

std::vector<Vec3> GetPosedPositions( const ModelDrawData& data, const MatrixPalette& pose )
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

std::vector<Vec3> PoseAt( const ModelDefinition& definition, const ModelDrawData& data, const AnimationClip* clip, double seconds )
{
	const Skeleton skeleton = PoseTestSkeleton( clip, seconds, definition.skeletonData );
	return GetPosedPositions( data, BuildTestPalette( skeleton, definition.palette ) );
}
} // namespace

TEST( ModelSourceTests, ANewModelIsEmpty )
{
	ModelSource source;
	EXPECT_TRUE( source.IsEmpty() );

	source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform() );
	EXPECT_TRUE( source.IsEmpty() );

	source.AddMesh( "triangle", MakeTriangle() );
	EXPECT_FALSE( source.IsEmpty() );
}

TEST( ModelSourceTests, AddingAMeshPutsItOnABoneOfItsOwn )
{
	ModelSource source;
	const u32   group = source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform(), false );
	const u32   mesh  = source.AddMesh( "triangle", MakeTriangle(), group );

	EXPECT_EQ( mesh, 0u );
	ASSERT_EQ( source.GetBoneCount(), 2u );
	ASSERT_EQ( source.bones.size(), 2u );
	EXPECT_EQ( source.meshes[mesh].bone, 1u );
	EXPECT_EQ( source.skeleton.bones[1].parent, group );
	EXPECT_EQ( source.skeleton.bones[1].name, "triangle" );
	EXPECT_FALSE( source.bones[1].bJoint );
	EXPECT_EQ( source.FindBone( "triangle" ), 1u );
	EXPECT_EQ( source.FindBone( "missing" ), ModelSource::kNoIndex );
}

TEST( ModelSourceTests, AChildSitsInsideItsParentUnderTheRoot )
{
	ModelSource source;
	source.skeleton.rootMatrix = GetMatrix44FromScaledTransform( ScaledTransform( Vec3( 0.0f, 0.0f, 0.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) ) );
	const u32 parent           = source.AddBone( "parent", ModelSource::kNoIndex, ScaledTransform( Vec3( 10.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ), Vec3::V_One ) );
	const u32 child            = source.AddBone( "child", parent, ScaledTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ) );

	EXPECT_TRUE( IsClose( TransformPoint( source.GetBoneMatrix( child ), Vec3::V_Zero ), Vec3( 20.0f, 0.0f, -2.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( source.GetBoneMatrix( 99 ), Vec3( 1.0f, 2.0f, 3.0f ) ), Vec3( 2.0f, 4.0f, 6.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( TransformPoint( source.GetMeshMatrix( 5 ), Vec3( 1.0f, 0.0f, 0.0f ) ), Vec3( 2.0f, 0.0f, 0.0f ), 1e-6f ) );
}

TEST( ModelSourceTests, EveryMeshDrawsAsOneMeshWhereItsBoneIs )
{
	ModelSource source;
	source.AddMesh( "triangle", MakeTriangle( "stone" ) );
	const u32 group = source.AddBone( "group", ModelSource::kNoIndex, ScaledTransform( Vec3( 0.0f, 5.0f, 0.0f ), Quat(), Vec3::V_One ) );
	source.AddMesh( "moved", MakeTriangle( "wood" ), group );
	source.materialLibraries = { "things.mtl" };

	ModelDefinition      definition;
	ModelDrawData        data;
	ModelSource::Lookups lookups;
	source.Build( definition, data, &lookups );

	ASSERT_EQ( data.meshes.size(), 2u );
	EXPECT_EQ( data.meshes[1].name, "moved" );
	EXPECT_EQ( data.meshes[1].subMeshes[0].materialSlot, "wood" );
	EXPECT_EQ( data.materialLibraries, source.materialLibraries );

	EXPECT_EQ( lookups.triangleToMesh, ( std::vector<u32>{ 0, 1 } ) );
	EXPECT_EQ( lookups.triangleToPolygon, ( std::vector<u32>{ 0, 0 } ) );
	EXPECT_TRUE( data.positions[data.indices[4]] == Vec3( 1.0f, 5.0f, 0.0f ) );
	EXPECT_TRUE( source.meshes[1].geometry.positions[1] == Vec3( 1.0f, 0.0f, 0.0f ) );
	EXPECT_EQ( lookups.vertexToPosition[data.indices[4]], 1u );
}

TEST( ModelSourceTests, NormalsTurnWithTheirBone )
{
	ModelSource source;
	source.AddMesh( "turned", MakeTriangle() );
	source.skeleton.bones[0].defaultTransform.rotation = GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) );

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );

	EXPECT_TRUE( IsClose( data.normals[0], Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( ModelSourceTests, ModelsNothingMovesGetNoSkeleton )
{
	ModelSource source;
	source.AddMesh( "triangle", MakeTriangle() );

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	EXPECT_TRUE( definition.skeletonData.IsEmpty() );
	EXPECT_TRUE( definition.palette.IsEmpty() );
	EXPECT_TRUE( data.boneIndices.empty() );
	EXPECT_TRUE( data.boneWeights.empty() );

	// Note: The caller can also ask for a skeleton, for something that moves the bones
	source.Build( definition, data, nullptr, true );
	EXPECT_EQ( definition.skeletonData.GetBoneCount(), 1u );
	EXPECT_EQ( data.boneWeights.size(), data.positions.size() );
}

TEST( ModelSourceTests, SkinnedModelsGetTheirSkeletonClipsAndAPaletteEntryPerBone )
{
	const ModelSource source = MakeSkinnedTriangle();

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	ASSERT_EQ( definition.skeletonData.GetBoneCount(), 2u );
	EXPECT_EQ( definition.skeletonData.bones[1].parent, SkeletonData::kNoParent );
	EXPECT_EQ( definition.animationLib.clips.size(), 1u );

	// Note: First the entry of the mesh, and then the one of the bone of its skin
	ASSERT_EQ( definition.palette.entries.size(), 2u );
	EXPECT_EQ( definition.palette.entries[0].bone, 0u );
	EXPECT_EQ( definition.palette.entries[1].bone, 1u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );
	ASSERT_EQ( data.boneWeights.size(), data.positions.size() );
	EXPECT_EQ( data.boneIndices[0][0], 1u );
	EXPECT_FLOAT_EQ( data.boneWeights[0].x, 1.0f );
}

TEST( ModelSourceTests, TheRestPoseLeavesEveryVertexWhereItIs )
{
	ModelDefinition definition;
	ModelDrawData   data;
	MakeSkinnedTriangle().Build( definition, data );

	const std::vector<Vec3> posed = PoseAt( definition, data, nullptr, 0.0 );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex], 1e-4f ) ) << vertex;
	}
}

TEST( ModelSourceTests, AMovingBoneMovesTheVerticesItWeighs )
{
	// Note: 1 along X in the file is half a meter in the model
	ModelDefinition definition;
	ModelDrawData   data;
	MakeSkinnedTriangle().Build( definition, data );

	const std::vector<Vec3> posed = PoseAt( definition, data, &definition.animationLib.clips[0], 1.0 );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex] + Vec3( 0.5f, 0.0f, 0.0f ), 1e-4f ) ) << vertex;
	}
}

TEST( ModelSourceTests, AnAnimatedMeshWithoutASkinFollowsItsOwnBone )
{
	ModelSource source;
	source.AddMesh( "triangle", MakeTriangle() );
	source.skeleton.bones[0].defaultTransform.position = Vec3( 0.0f, 2.0f, 0.0f );
	source.animationLib.clips.push_back( MakeSlide( 0, Vec3( 0.0f, 2.0f, 0.0f ) ) );

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	ASSERT_EQ( definition.palette.entries.size(), 1u );

	const std::vector<Vec3> posed = PoseAt( definition, data, &definition.animationLib.clips[0], 1.0 );
	for( u64 vertex = 0; vertex < posed.size(); ++vertex )
	{
		EXPECT_TRUE( IsClose( posed[vertex], data.positions[vertex] + Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) ) << vertex;
	}
}

TEST( ModelSourceTests, VerticesFollowTheirFourStrongestBonesWeighedToOne )
{
	ModelSource source = MakeSkinnedTriangle();
	for( int i = 0; i < 4; ++i )
	{
		source.meshes[0].skin.bones.push_back( ModelSource::SkinBone{ source.AddBone( "extra", ModelSource::kNoIndex, ScaledTransform(), true ) } );
	}

	source.meshes[0].geometry.weights = { { VertexWeight{ 0, 0.1f }, VertexWeight{ 1, 0.2f }, VertexWeight{ 2, 0.3f }, VertexWeight{ 3, 0.4f }, VertexWeight{ 4, 0.5f } }, {}, { VertexWeight{ 2, 0.5f } } };

	ModelDefinition      definition;
	ModelDrawData        data;
	ModelSource::Lookups lookups;
	source.Build( definition, data, &lookups );
	ASSERT_EQ( definition.palette.entries.size(), 6u );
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

TEST( ModelSourceTests, MaterialsAreFoundByName )
{
	ModelSource  source;
	MaterialData stone;
	stone.name = "stone";
	source.materials.push_back( stone );
	EXPECT_EQ( source.FindMaterial( "stone" ), &source.materials[0] );
	EXPECT_EQ( source.FindMaterial( "wood" ), nullptr );
}
