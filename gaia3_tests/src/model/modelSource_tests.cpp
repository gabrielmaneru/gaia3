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

// Note: Checks what everything that goes over the bones relies on
void ExpectSorted( const SkeletonData& data )
{
	const u32 count = static_cast<u32>( data.bones.size() );
	for( u32 bone = 0; bone < count; ++bone )
	{
		const u32 parent = data.bones[bone].parent;
		EXPECT_TRUE( parent < bone || parent == SkeletonData::kNoParent ) << bone;
		EXPECT_GT( data.bones[bone].end, bone );
		EXPECT_LE( data.bones[bone].end, count );
		for( u32 other = 0; other < count; ++other )
		{
			u32 above = other;
			while( above != bone && above != SkeletonData::kNoParent )
			{
				above = data.bones[above].parent;
			}
			EXPECT_EQ( above == bone, other >= bone && other < data.bones[bone].end ) << other << " under " << bone;
		}
	}
}

std::string GetOrder( const SkeletonData& data )
{
	std::string names;
	for( const BoneData& bone : data.bones )
	{
		names += ( names.empty() ? "" : " " ) + bone.name;
	}
	return names;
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
	source.materialLibraries = { "testThings.mtl" };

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

TEST( ModelSourceTests, SkinnedModelsGetTheirSkeletonAndAPaletteEntryPerBone )
{
	const ModelSource source = MakeSkinnedTriangle();

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	ASSERT_EQ( definition.skeletonData.GetBoneCount(), 2u );
	EXPECT_EQ( definition.skeletonData.bones[1].parent, SkeletonData::kNoParent );

	// Note: First the entry of the mesh, and then the one of the bone of its skin
	ASSERT_EQ( definition.palette.entries.size(), 2u );
	EXPECT_EQ( definition.palette.entries[0].bone, 0u );
	EXPECT_EQ( definition.palette.entries[1].bone, 1u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );
	ASSERT_EQ( data.boneWeights.size(), data.positions.size() );
	EXPECT_EQ( data.boneIndices[0][0], 1u );
	EXPECT_FLOAT_EQ( data.boneWeights[0].x, 1.0f );
}

TEST( ModelSourceTests, OneWithoutASkinKeepsItsBonesWhenItHasASkeleton )
{
	ModelSource source;
	source.AddMesh( "triangle", MakeTriangle() );
	source.skeletonName = "testRobot";

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	EXPECT_EQ( definition.skeletonName, "testRobot" );
	EXPECT_EQ( definition.skeletonData.GetBoneCount(), 1u );
	EXPECT_EQ( data.boneWeights.size(), data.positions.size() );
}

TEST( ModelSourceTests, AModelFindsTheBonesOfItsSkeleton )
{
	constexpr u32 kNoBone = SkeletonHierarchy::kNoBone;
	ModelSource   source;
	source.skeletonName = "testRobot";
	const u32 hip       = source.AddBone( "Hip", kNoBone, ScaledTransform(), true );
	const u32 twist     = source.AddBone( "Twist", hip, ScaledTransform(), true );
	source.AddBone( "Hand", twist, ScaledTransform(), true );
	source.AddBone( "Knee", hip, ScaledTransform(), true );
	source.SortBones();
	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );

	// Note: In another order, and with a bone of its own between two of them
	const SkeletonHierarchy skeleton{ { { "Hip", kNoBone }, { "Knee", 0 }, { "Hand", 0 } } };
	EXPECT_EQ( definition.LinkSkeleton( skeleton ), "" );
	EXPECT_EQ( definition.dofData.clipBones, ( std::vector<u32>{ source.FindBone( "Hip" ), source.FindBone( "Knee" ), source.FindBone( "Hand" ) } ) );

	// Note: No clip moves one that isn't up to date
	EXPECT_EQ( definition.LinkSkeleton( SkeletonHierarchy{ { { "Hip", kNoBone }, { "Tail", 0 }, { "Hand", 0 } } } ), "it has no bone Tail" );
	EXPECT_EQ( definition.dofData.clipBones, ( std::vector<u32>{ kNoBone, kNoBone, kNoBone } ) );
	EXPECT_EQ( definition.LinkSkeleton( SkeletonHierarchy{ { { "Hip", kNoBone }, { "Knee", 0 }, { "Hand", 1 } } } ), "its bone Hand is under Hip instead of Knee" );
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
	ModelDefinition   definition;
	ModelDrawData     data;
	const ModelSource source = MakeSkinnedTriangle();
	source.Build( definition, data );

	const std::vector<Vec3> posed = PoseAt( definition, data, &source.animationLib.clips[0], 1.0 );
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

	const std::vector<Vec3> posed = PoseAt( definition, data, &source.animationLib.clips[0], 1.0 );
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

TEST( ModelSourceTests, SortingTheBonesTakesEverythingThatUsesThem )
{
	// Note: The elbow goes to the end of the list, after the leg, though it is under the arm
	ModelSource source;
	const u32   hips = source.AddBone( "Hips", ModelSource::kNoIndex, ScaledTransform(), true );
	const u32   arm  = source.AddBone( "Arm", hips, ScaledTransform(), true );
	const u32   leg  = source.AddBone( "Leg", hips, ScaledTransform(), true );
	EXPECT_EQ( source.skeleton.bones[hips].end, 3u );
	EXPECT_EQ( source.skeleton.bones[arm].end, 2u );
	const u32 mesh  = source.AddMesh( "Shirt", PolygonMesh(), arm );
	const u32 elbow = source.AddBone( "Elbow", arm, ScaledTransform( Vec3( 0.0f, 3.0f, 0.0f ), Quat(), Vec3::V_One ), true );

	source.bones[leg].Editor_bDeform = false;
	source.meshes[mesh].skin.bones.resize( 2 );
	source.meshes[mesh].skin.bones[0].bone = leg;
	source.meshes[mesh].skin.bones[1].bone = elbow;
	AnimationClip::Channel channel;
	channel.bone = elbow;
	source.animationLib.clips.push_back( AnimationClip() );
	source.animationLib.clips[0].layers.push_back( AnimationClip::Layer{ "base", { channel } } );

	const std::vector<u32> newIndex = source.SortBones();
	ASSERT_EQ( newIndex.size(), 5u );
	EXPECT_EQ( newIndex[elbow], source.FindBone( "Elbow" ) );
	EXPECT_LT( source.FindBone( "Elbow" ), source.FindBone( "Leg" ) );
	EXPECT_EQ( source.skeleton.bones[arm].end, 4u );
	EXPECT_EQ( source.meshes[mesh].bone, source.FindBone( "Shirt" ) );
	EXPECT_EQ( source.meshes[mesh].skin.bones[0].bone, source.FindBone( "Leg" ) );
	EXPECT_EQ( source.meshes[mesh].skin.bones[1].bone, source.FindBone( "Elbow" ) );
	EXPECT_EQ( source.animationLib.clips[0].layers[0].channels[0].bone, source.FindBone( "Elbow" ) );
	EXPECT_FALSE( source.bones[source.FindBone( "Leg" )].Editor_bDeform );
	EXPECT_FALSE( source.bones[source.FindBone( "Shirt" )].bJoint );
	EXPECT_TRUE( source.bones[source.FindBone( "Elbow" )].bJoint );
}

TEST( ModelSourceTests, SortingPutsEveryBoneNextToTheOthersUnderItsParent )
{
	// Note: The hand comes before its arm, as a file can have the bones in any order
	constexpr u32 kNone = SkeletonData::kNoParent;
	ModelSource   source;
	source.skeleton.bones = { { "Hand", 2, {} }, { "Hips", kNone, {} }, { "Arm", 3, {} }, { "Chest", 1, {} }, { "Leg", 1, {} }, { "Head", 3, {} }, { "Prop", kNone, {} } };
	source.bones.resize( source.GetBoneCount() );

	EXPECT_EQ( source.SortBones(), ( std::vector<u32>{ 3, 0, 2, 1, 5, 4, 6 } ) );
	EXPECT_EQ( GetOrder( source.skeleton ), "Hips Chest Arm Hand Head Leg Prop" );
	EXPECT_EQ( source.skeleton.bones[0].end, 6u );
	EXPECT_EQ( source.skeleton.bones[1].end, 5u );
	EXPECT_EQ( source.skeleton.bones[2].end, 4u );
	ExpectSorted( source.skeleton );

	// Note: Sorting it again changes nothing
	EXPECT_EQ( source.SortBones(), ( std::vector<u32>{ 0, 1, 2, 3, 4, 5, 6 } ) );
	ExpectSorted( source.skeleton );
	EXPECT_TRUE( ModelSource().SortBones().empty() );
}

TEST( ModelSourceTests, SortingCutsALoopOfParents )
{
	ModelSource source;
	source.skeleton.bones = { { "Tip", 2, {} }, { "First", 2, {} }, { "Second", 1, {} }, { "Root", 9, {} }, { "Self", 4, {} } };
	source.bones.resize( source.GetBoneCount() );
	source.SortBones();
	EXPECT_EQ( source.GetBoneCount(), 5u );
	EXPECT_EQ( source.skeleton.bones[source.FindBone( "Root" )].parent, SkeletonData::kNoParent );
	ExpectSorted( source.skeleton );
}

TEST( ModelSourceTests, SortingAnyTreeKeepsTheParents )
{
	// Note: Trees with the bones in a random order
	u32 random = 7;
	for( int tree = 0; tree < 50; ++tree )
	{
		ModelSource source;
		const u32   count = 1 + static_cast<u32>( tree );
		for( u32 i = 0; i < count; ++i )
		{
			random = random * 1103515245u + 12345u;

			// Note: Multiplying by a prime mixes the indices, and a parent is one that comes before in the unmixed order
			source.skeleton.bones.push_back( BoneData{ std::to_string( i ), SkeletonData::kNoParent, {} } );
			const u32 above = i > 0 ? ( random >> 16 ) % ( i + 1 ) : i;
			if( above < i )
			{
				source.skeleton.bones[i].parent = above;
			}
		}
		std::vector<BoneData> mixed( count );
		const auto            mixFn = [count]( u32 i ) { return count % 53 != 0 ? ( i * 53 + 5 ) % count : i; };
		for( u32 i = 0; i < count; ++i )
		{
			mixed[mixFn( i )] = source.skeleton.bones[i];
			if( source.skeleton.bones[i].parent != SkeletonData::kNoParent )
			{
				mixed[mixFn( i )].parent = mixFn( source.skeleton.bones[i].parent );
			}
		}

		source.skeleton.bones = mixed;
		source.bones.resize( count );
		const std::vector<u32> newIndex = source.SortBones();
		ExpectSorted( source.skeleton );
		for( u32 i = 0; i < count; ++i )
		{
			EXPECT_EQ( source.skeleton.bones[newIndex[i]].name, mixed[i].name );
			const u32 parent = mixed[i].parent;
			EXPECT_EQ( source.skeleton.bones[newIndex[i]].parent, parent < count ? newIndex[parent] : SkeletonData::kNoParent );
		}
	}
}

TEST( ModelSourceTests, OnlyTheJointsAreInItsHierarchy )
{
	// Note: A group between two joints doesn't count, and neither does a mesh in a hand
	ModelSource source;
	const u32   armature = source.AddBone( "Armature", ModelSource::kNoIndex, ScaledTransform() );
	const u32   hip      = source.AddBone( "Hip", armature, ScaledTransform(), true );
	const u32   group    = source.AddBone( "Group", hip, ScaledTransform() );
	const u32   hand     = source.AddBone( "Hand", group, ScaledTransform(), true );
	source.AddBone( "Sword", hand, ScaledTransform() );
	source.AddBone( "Finger", hand, ScaledTransform(), true );
	EXPECT_EQ( source.GetHierarchy().bones, ( std::vector<SkeletonHierarchy::Bone>{ { "Hip", SkeletonHierarchy::kNoBone }, { "Hand", 0 }, { "Finger", 1 } } ) );

	// Note: Without joints, any bone can be one that the clips move
	for( ModelSource::BoneDetails& details : source.bones )
	{
		details.bJoint = false;
	}
	EXPECT_EQ( source.GetHierarchy().bones.size(), 6u );
}
