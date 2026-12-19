#include "jointTests.h"

#include <gfx/model/utils/fbxFile.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/colliderAsset.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>

// The humanoid the labs share, the only asset with a skeleton and the bodies and joints of a ragdoll
class HumanoidTests : public JointTests
{
protected:
	void SetUp() override
	{
		ASSERT_TRUE( FbxFile::Import( LABS_ASSETS_PATH "models/humanoid.fbx", m_Asset ) );
		ASSERT_TRUE( ColliderAsset::ReadFile( LABS_ASSETS_PATH "colliders/humanoid.collider", m_Data ) );
	}

	// Note: Their pose is the model's
	void AddRagdoll( const RigidTransform& place )
	{
		constexpr float kLiters = 1000.0f;

		const u64 firstObject = m_Objects.size();
		for( const ColliderBody& body : m_Data.bodies )
		{
			unique<CompoundCollider> compound = new_unique<CompoundCollider>();
			for( const ColliderShape& shape : body.shapes )
			{
				RigidTransform   pose;
				unique<Collider> collider = MakeCollider( shape, Vec3::V_One, pose );
				compound->AddShape( std::move( collider ), pose, shape.density );
			}
			const float mass = compound->GetMassProperties().volume * kLiters;
			AddObject( std::move( compound ), place, mass );
		}
		for( const ColliderJoint& joint : m_Data.joints )
		{
			m_Joints.push_back( MakeJoint( joint, &m_Objects[firstObject + joint.first]->body, &m_Objects[firstObject + joint.second]->body, place ) );
			m_World.AddJoint( m_Joints.back().get() );
		}
	}

	// Note: In radians, 0 inside its limits
	static float GetPastLimit( const Joint& joint )
	{
		if( const BallJoint* ball = dynamic_cast<const BallJoint*>( &joint ) )
		{
			const float twist = Max( ball->GetLowestTwist() - ball->GetTwist(), ball->GetTwist() - ball->GetHighestTwist() );
			return Max( 0.0f, Max( ball->GetLean() - ball->GetCone(), twist ) );
		}
		const HingeJoint& hinge = dynamic_cast<const HingeJoint&>( joint );
		return Max( 0.0f, Max( hinge.GetLowestAngle() - hinge.GetAngle(), hinge.GetAngle() - hinge.GetHighestAngle() ) );
	}

	ModelAsset                 m_Asset;
	ColliderData               m_Data;
	std::vector<unique<Joint>> m_Joints;
};

TEST_F( HumanoidTests, EachBodyMovesTheBoneOfItsLabel )
{
	EXPECT_EQ( m_Data.bodies.size(), 15u );
	EXPECT_EQ( m_Data.joints.size(), 14u );
	for( const ColliderBody& body : m_Data.bodies )
	{
		ASSERT_LT( body.bone, m_Asset.GetBoneCount() );
		EXPECT_EQ( m_Asset.skeleton.bones[body.bone].name, body.boneLabel );
		EXPECT_TRUE( m_Asset.bones[body.bone].bJoint );
	}

	// Note: Each one turns around the bone of its second body, held to the bone above
	for( const ColliderJoint& joint : m_Data.joints )
	{
		const u32 bone = m_Data.bodies[joint.second].bone;
		EXPECT_EQ( m_Asset.skeleton.bones[bone].parent, m_Data.bodies[joint.first].bone );
		EXPECT_TRUE( IsClose( joint.place.position, Vec3( m_Asset.GetBoneMatrix( bone ).col[3] ), 1e-4f ) );
	}
}

TEST_F( HumanoidTests, LooksToTheFront )
{
	// Note: Its toes are ahead of its ankle, and its right hand is at the right
	for( const ColliderBody& body : m_Data.bodies )
	{
		const Vec3 bone( m_Asset.GetBoneMatrix( body.bone ).col[3] );
		if( body.label == "Foot.L" || body.label == "Foot.R" )
		{
			EXPECT_GT( ( body.shapes[0].pose.position - bone ).Dot( Vec3::V_Front ), 0.0f );
		}
		if( body.label == "Hand.R" )
		{
			EXPECT_GT( bone.Dot( Vec3::V_Right ), 0.0f );
		}
	}
}

TEST_F( HumanoidTests, ItsShapesAreAroundTheModel )
{
	// Note: Its neck goes a bit into its chest
	constexpr float kReach = 0.05f;

	ModelData model;
	m_Asset.BuildModelData( model );
	ASSERT_EQ( model.boneIndices.size(), model.positions.size() );
	std::vector<BoundingBox> modelBounds( m_Asset.GetBoneCount() );
	for( u64 i = 0; i < model.positions.size(); ++i )
	{
		modelBounds[model.palette.entries[model.boneIndices[i][0]].bone].Add( model.positions[i] );
	}

	for( const ColliderBody& body : m_Data.bodies )
	{
		RigidTransform         pose;
		const unique<Collider> collider = MakeCollider( body.shapes[0], Vec3::V_One, pose );
		collider->SetPose( pose );
		const BoundingBox bounds = collider->GetBounds();
		EXPECT_TRUE( IsClose( modelBounds[body.bone].min, bounds.min, kReach ) ) << body.label;
		EXPECT_TRUE( IsClose( modelBounds[body.bone].max, bounds.max, kReach ) ) << body.label;
	}
}

TEST_F( HumanoidTests, StandsInsideItsLimits )
{
	AddRagdoll( RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 20.0f, 70.0f, 10.0f ) ) ) );
	for( const unique<Joint>& joint : m_Joints )
	{
		EXPECT_LT( GetStretch( *joint ), 1e-4f );
		EXPECT_LT( GetPastLimit( *joint ), 1e-3f );
	}
}

TEST_F( HumanoidTests, FallsAndComesToRest )
{
	constexpr float kHeight  = 2.0f;
	constexpr float kAtRest  = 0.05f;
	constexpr float kStretch = 0.005f;

	AddObject( new_unique<BoxCollider>( Vec3( 20.0f, 0.5f, 20.0f ) ), RigidTransform( Vec3( 0.0f, -0.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Static );
	AddRagdoll( RigidTransform( Vec3( 0.0f, kHeight, 0.0f ), GetQuatFromEuler( Vec3( 50.0f, 0.0f, 20.0f ) ) ) );
	RunSeconds( 10.0f );
	for( const unique<Object>& object : m_Objects )
	{
		EXPECT_LT( object->body.GetLinearVelocity().Length(), kAtRest );
		if( object->body.GetType() == BodyType::Dynamic )
		{
			EXPECT_GT( object->body.GetCentroid().y, 0.0f );
			EXPECT_LT( object->body.GetCentroid().y, 1.0f );
		}
	}
	for( const unique<Joint>& joint : m_Joints )
	{
		EXPECT_LT( GetStretch( *joint ), kStretch );
		EXPECT_LT( GetPastLimit( *joint ), ToRadians( 5.0f ) );
	}
}
