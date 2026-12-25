#include "bodyOperations.h"
#include "polygonPrimitives.h"
#include "testAsserts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/physics/colliderAsset.h>

#include <gtest/gtest.h>

#include <math.h>
#include <string>
#include <utility>
#include <vector>

namespace
{
ScaledTransform MakePlace( const Vec3& position )
{
	return ScaledTransform( position, Quat::V_Identity, Vec3::V_One );
}

// Note: Makes a body for each letter of labels, and a joint for each pair of letters
ColliderData MakeBodies( const std::string& labels, const std::vector<std::string>& pairs )
{
	ColliderData data;
	for( const char label : labels )
	{
		ColliderBody& body              = data.bodies.emplace_back();
		body.Editor_label               = std::string( 1, label );
		body.shapes.emplace_back().type = ColliderType::Box;
	}
	for( const std::string& pair : pairs )
	{
		ColliderJoint& joint = data.joints.emplace_back();
		joint.first          = static_cast<u32>( labels.find( pair[0] ) );
		joint.second         = static_cast<u32>( labels.find( pair[1] ) );
	}
	return data;
}

std::vector<std::string> GetPairs( const ColliderData& data )
{
	std::vector<std::string> pairs;
	for( const ColliderJoint& joint : data.joints )
	{
		pairs.push_back( data.bodies[joint.first].Editor_label + data.bodies[joint.second].Editor_label );
	}
	return pairs;
}

// Note: An arm that hangs down, with a twist bone halfway that doesn't need a body
ModelSource MakeArm()
{
	ModelSource source;
	const u32   shoulder = source.AddBone( "Shoulder", ModelSource::kNoIndex, MakePlace( Vec3( 0.0f, 10.0f, 0.0f ) ), true );
	const u32   twist    = source.AddBone( "Twist", shoulder, MakePlace( Vec3( 0.0f, -1.0f, 0.0f ) ), true );
	const u32   elbow    = source.AddBone( "Elbow", twist, MakePlace( Vec3( 0.0f, -1.0f, 0.0f ) ), true );
	for( const auto& [bone, length] : { std::pair<u32, float>( shoulder, 1.0f ), std::pair<u32, float>( twist, 1.0f ), std::pair<u32, float>( elbow, 3.0f ) } )
	{
		PolygonMesh mesh = PolygonPrimitives::MakeCube( 1.0f );
		for( Vec3& position : mesh.positions )
		{
			position = Vec3( position.x * 0.4f, ( position.y - 0.5f ) * length, position.z * 0.4f );
		}
		source.meshes[source.AddMesh( source.skeleton.bones[bone].name, mesh )].bone = bone;
	}
	return source;
}
} // namespace

TEST( BodyOperationsTests, DeletingABodyOnlyTakesItsJoints )
{
	ColliderData data = MakeBodies( "ABCD", { "AB", "BC", "CD", "DA" } );
	BodyOperations::DeleteBody( data, 1 );
	EXPECT_EQ( GetPairs( data ), ( std::vector<std::string>{ "CD", "DA" } ) );
	BodyOperations::DeleteBody( data, 2 );
	EXPECT_EQ( GetPairs( data ), std::vector<std::string>() );
	EXPECT_EQ( data.bodies.size(), 2u );
}

TEST( BodyOperationsTests, MovingABodyKeepsEachJointBetweenTheSameTwo )
{
	const std::vector<std::string> pairs = { "AB", "BC", "CD", "DA", "AC" };
	for( u32 from = 0; from < 4; ++from )
	{
		for( u32 to = 0; to < 4; ++to )
		{
			ColliderData      data  = MakeBodies( "ABCD", pairs );
			const std::string label = data.bodies[from].Editor_label;
			BodyOperations::MoveBody( data, from, to );
			EXPECT_EQ( data.bodies[to].Editor_label, label );
			EXPECT_EQ( GetPairs( data ), pairs ) << from << " to " << to;
		}
	}
}

TEST( BodyOperationsTests, ABodyWithoutShapesGoes )
{
	ColliderData data = MakeBodies( "ABC", { "AB", "BC", "CA" } );
	data.bodies[2].shapes.emplace_back();
	EXPECT_EQ( BodyOperations::MoveShape( data, 0, 0, 2 ), 1u );
	EXPECT_EQ( GetPairs( data ), std::vector<std::string>{ "BC" } );
	EXPECT_EQ( data.bodies[1].shapes.size(), 3u );
	EXPECT_EQ( data.bodies[1].shapes[2].type, ColliderType::Box );

	EXPECT_EQ( BodyOperations::MoveShape( data, 1, 0, 0 ), 0u );
	EXPECT_EQ( data.bodies.size(), 2u );
	EXPECT_EQ( BodyOperations::MoveShape( data, 1, 0, 1 ), 1u );
	EXPECT_EQ( data.bodies[1].shapes.size(), 2u );

	BodyOperations::DeleteShape( data, 1, 0 );
	EXPECT_EQ( data.bodies.size(), 2u );
	BodyOperations::DeleteShape( data, 1, 0 );
	EXPECT_EQ( data.bodies.size(), 1u );
	EXPECT_TRUE( data.joints.empty() );
}

TEST( BodyOperationsTests, BonesInAnotherOrderAreFoundAgain )
{
	ModelSource  source = MakeArm();
	ColliderData data   = MakeBodies( "ABC", {} );
	BodyOperations::SetBone( data.bodies[0], source, 0 );
	BodyOperations::SetBone( data.bodies[1], source, 2 );
	EXPECT_EQ( data.bodies[1].Editor_boneLabel, "Elbow" );
	EXPECT_TRUE( BodyOperations::FindBones( data, source ).empty() );

	ModelSource other;
	other.AddBone( "Elbow", ModelSource::kNoIndex, ScaledTransform() );
	other.AddBone( "Wrist", 0, ScaledTransform() );
	EXPECT_EQ( BodyOperations::FindBones( data, other ), std::vector<std::string>{ "Shoulder" } );
	EXPECT_EQ( data.bodies[0].bone, ColliderBody::kNoBone );
	EXPECT_EQ( data.bodies[1].bone, 0u );
	EXPECT_EQ( data.bodies[2].bone, ColliderBody::kNoBone );

	// Note: Finds the bone again once the model has it
	EXPECT_TRUE( BodyOperations::FindBones( data, source ).empty() );
	EXPECT_EQ( data.bodies[0].bone, 0u );
	EXPECT_EQ( data.bodies[1].bone, 2u );
}

TEST( BodyOperationsTests, BodiesFromBonesAreAroundWhatEachMoves )
{
	const ModelSource source = MakeArm();
	ColliderData      data;
	EXPECT_EQ( BodyOperations::AddBodiesFromBones( data, source, { 2, 0 } ), 2u );
	ASSERT_EQ( data.bodies.size(), 2u );
	EXPECT_EQ( data.bodies[0].Editor_label, "Shoulder" );
	EXPECT_EQ( data.bodies[0].bone, 0u );
	EXPECT_EQ( data.bodies[1].bone, 2u );

	// Note: The upper body also has the part that its twist bone moves
	const float middles[] = { 9.0f, 6.5f };
	const float lengths[] = { 2.0f, 3.0f };
	for( u32 i = 0; i < 2; ++i )
	{
		ASSERT_EQ( data.bodies[i].shapes.size(), 1u );
		const ColliderShape& capsule = data.bodies[i].shapes[0];
		EXPECT_EQ( capsule.type, ColliderType::Capsule );
		EXPECT_TRUE( IsClose( capsule.pose.position, Vec3( 0.0f, middles[i], 0.0f ), 1e-4f ) );
		EXPECT_NEAR( fabsf( capsule.pose.rotation.Rotate( Vec3::V_Up ).y ), 1.0f, 1e-4f );
		EXPECT_NEAR( capsule.height, lengths[i], 1e-4f );
		EXPECT_NEAR( capsule.radius, sqrtf( 0.08f ), 1e-4f );
	}

	// Note: As a hull, it is made around the same meshes
	EXPECT_EQ( data.bodies[0].shapes[0].Editor_settings.meshes, ( std::vector<std::string>{ "Shoulder", "Twist" } ) );
	EXPECT_EQ( data.bodies[1].shapes[0].Editor_settings.meshes, std::vector<std::string>{ "Elbow" } );

	// Note: The bones with a body don't get another one, but the twist bone can still get its own
	EXPECT_EQ( BodyOperations::AddBodiesFromBones( data, source, { 0, 1, 2 } ), 1u );
	EXPECT_NEAR( data.bodies[2].shapes[0].pose.position.y, 8.5f, 1e-4f );
}

TEST( BodyOperationsTests, JointsFromBonesSkipTheBonesWithoutABody )
{
	const ModelSource source = MakeArm();
	ColliderData      data;
	BodyOperations::AddBodiesFromBones( data, source, { 0, 2 } );
	EXPECT_EQ( BodyOperations::AddJointsFromBones( data, source ), 1u );
	EXPECT_EQ( BodyOperations::AddJointsFromBones( data, source ), 0u );
	ASSERT_EQ( data.joints.size(), 1u );
	EXPECT_EQ( data.joints[0].first, 0u );
	EXPECT_EQ( data.joints[0].second, 1u );
	EXPECT_TRUE( IsClose( data.joints[0].place.position, Vec3( 0.0f, 8.0f, 0.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( data.joints[0].place.rotation.Rotate( Vec3::V_Up ), Vec3::V_Up, 1e-4f ) );

	// Note: The twist bone is the nearest one above when it has a body
	ColliderData all;
	BodyOperations::AddBodiesFromBones( all, source, { 0, 1, 2 } );
	EXPECT_EQ( BodyOperations::AddJointsFromBones( all, source ), 2u );
	EXPECT_EQ( all.joints[1].first, 1u );
	EXPECT_EQ( all.joints[1].second, 2u );

	// Note: A body without a bone doesn't get joints
	ColliderData loose = MakeBodies( "AB", {} );
	EXPECT_EQ( BodyOperations::AddJointsFromBones( loose, source ), 0u );
}

// Note: This model's bodies were made by hand, so the ones made from its bones should be about the same
TEST( BodyOperationsTests, BonesOfASkinnedModelGiveItsBodiesAndJoints )
{
	ModelSource  source;
	ColliderData byHand;
	ASSERT_TRUE( FbxFile::Import( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx", source ) );
	ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.collider", byHand ) );
	EXPECT_TRUE( BodyOperations::FindBones( byHand, source ).empty() );

	std::vector<u32> bones;
	for( const ColliderBody& body : byHand.bodies )
	{
		bones.push_back( body.bone );
	}
	ColliderData made;
	EXPECT_EQ( BodyOperations::AddBodiesFromBones( made, source, bones ), byHand.bodies.size() );
	EXPECT_EQ( BodyOperations::AddJointsFromBones( made, source ), byHand.joints.size() );

	for( const ColliderBody& body : made.bodies )
	{
		for( const ColliderBody& other : byHand.bodies )
		{
			if( body.bone == other.bone )
			{
				EXPECT_TRUE( IsClose( BodyOperations::GetMiddle( body ), BodyOperations::GetMiddle( other ), 0.05f ) ) << body.Editor_label;
			}
		}

		// Note: The chest doesn't lean to one of the arms
		if( body.Editor_label == "Chest" )
		{
			EXPECT_NEAR( BodyOperations::GetMiddle( body ).x, 0.0f, 1e-3f );
		}
	}
	for( const ColliderJoint& joint : made.joints )
	{
		bool bFound = false;
		for( const ColliderJoint& other : byHand.joints )
		{
			const bool bSameBones = made.bodies[joint.first].bone == byHand.bodies[other.first].bone && made.bodies[joint.second].bone == byHand.bodies[other.second].bone;
			bFound |= bSameBones && IsClose( joint.place.position, other.place.position, 1e-4f );
		}
		EXPECT_TRUE( bFound ) << made.bodies[joint.second].Editor_label;
	}
}

TEST( BodyOperationsTests, MeshesOfOtherBonesStayBehind )
{
	const ModelSource source    = MakeArm();
	ColliderData      data      = MakeBodies( "A", {} );
	ColliderShape&    hull      = data.bodies[0].shapes[0];
	hull.type                   = ColliderType::Hull;
	hull.Editor_settings.meshes = { "Shoulder", "Twist", "Elbow" };
	EXPECT_TRUE( BodyOperations::GetStrayMeshes( data.bodies[0], source ).empty() );

	BodyOperations::SetBone( data.bodies[0], source, 1 );
	EXPECT_EQ( BodyOperations::GetStrayMeshes( data.bodies[0], source ), std::vector<std::string>{ "Shoulder" } );
	BodyOperations::SetBone( data.bodies[0], source, 0 );
	EXPECT_TRUE( BodyOperations::GetStrayMeshes( data.bodies[0], source ).empty() );
}

TEST( BodyOperationsTests, WhatHangsFromAJointMovesWithIt )
{
	ColliderData data = MakeBodies( "ABCDE", { "AB", "BC", "DC", "AE" } );
	EXPECT_EQ( BodyOperations::GetMovedBodies( data, 0 ), ( std::vector<u32>{ 1, 2, 3 } ) );
	EXPECT_EQ( BodyOperations::GetMovedBodies( data, 1 ), ( std::vector<u32>{ 2, 3 } ) );
	EXPECT_EQ( BodyOperations::GetMovedBodies( data, 3 ), std::vector<u32>{ 4 } );

	// Note: In a loop, the first body doesn't move either
	ColliderData loop = MakeBodies( "ABC", { "AB", "BC", "CA" } );
	EXPECT_EQ( BodyOperations::GetMovedBodies( loop, 0 ), ( std::vector<u32>{ 1, 2 } ) );
}
