#include "../physics/joints/jointTests.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/compoundCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>

// The joints that the Physics Lab keeps moving, which hang from a crane or have a motor
class MovingJointsTests : public JointTests
{
protected:
	void AddFloor()
	{
		AddObject( new_unique<BoxCollider>( Vec3( 10.0f, 0.5f, 10.0f ) ), RigidTransform( Vec3( 0.0f, -3.5f, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Static );
	}

	PhysicsActor& AddCrane( const Vec3& bottom )
	{
		const Vec3 halfSize( 0.2f, 0.1f, 0.2f );
		return AddObject( new_unique<BoxCollider>( halfSize ), RigidTransform( bottom + Vec3( 0.0f, halfSize.y, 0.0f ), Quat::V_Identity ), 1.0f, BodyType::Kinematic );
	}

	// Note: Goes from side to side, and slows down before it turns around
	void RunWithCrane( PhysicsActor& crane, float seconds, float topSpeed = 1.5f )
	{
		constexpr float kReach        = 1.2f;
		constexpr float kAcceleration = 4.0f;

		float     direction = 1.0f;
		const int steps     = static_cast<int>( roundf( seconds / m_World.GetStepTime() ) );
		for( int i = 0; i < steps; ++i )
		{
			const float x = crane.GetPose().position.x;
			if( fabsf( x ) > kReach )
			{
				direction = x > 0.0f ? -1.0f : 1.0f;
			}
			const float speed  = crane.GetLinearVelocity().x;
			const float change = kAcceleration * m_World.GetStepTime();
			crane.SetLinearVelocity( Vec3( speed + Clamp( direction * topSpeed - speed, -change, change ), 0.0f, 0.0f ) );
			m_World.Update( m_World.GetStepTime() );
			for( const Joint* joint : m_World.GetJoints() )
			{
				m_MostStretched = Max( m_MostStretched, GetStretch( *joint ) );
			}
		}
	}

	float m_MostStretched = 0.0f;
};

TEST_F( MovingJointsTests, ARagdollHangsFromACraneByOneHand )
{
	constexpr float kMass = 74.0f;
	constexpr u32   kHand = 11;

	ColliderData data;
	ASSERT_TRUE( ColliderAsset::ReadFile( GAIA3_ASSETS_PATH "colliders/humanoid.collider", data ) );

	AddFloor();
	const Vec3    place( 0.0f, 1.0f, 0.0f );
	PhysicsActor& crane = AddCrane( place + Vec3( 0.0f, 0.06f, 0.0f ) );

	const Vec3 hand( 0.205f, 0.69f, 0.0f );
	const Quat turn = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) );

	unique<CompoundCollider> collider = new_unique<CompoundCollider>();
	std::vector<u32>         bodies;
	for( u32 i = 0; i < data.bodies.size(); ++i )
	{
		for( const ColliderShape& shape : data.bodies[i].shapes )
		{
			RigidTransform   pose;
			unique<Collider> piece = MakeCollider( shape, Vec3::V_One, pose );
			collider->AddShape( std::move( piece ), pose, shape.density );
			bodies.push_back( i );
		}
	}
	PhysicsActor& ragdoll = *m_World.CreateActor();
	ragdoll.SetInterpolatedPose( RigidTransform( place - turn.Rotate( hand ), turn ) );
	ragdoll.SetCollider( std::move( collider ), bodies );
	ragdoll.SetMass( kMass );
	for( const ColliderJoint& joint : data.joints )
	{
		ragdoll.AddJoint( MakeJoint( joint, &ragdoll, joint.first, &ragdoll, joint.second, RigidTransform() ) );
	}
	ragdoll.IgnoreOverlaps();
	ragdoll.AddJoint( new_unique<BallJoint>( &crane, 0, &ragdoll, kHand, UnTransform( crane.GetPose(), RigidTransform( place, Quat::V_Identity ) ) ) );
	RunWithCrane( crane, 30.0f );
	EXPECT_LT( m_MostStretched, 0.03f );

	// Note: It keeps hanging, over the floor
	EXPECT_LT( ragdoll.GetCentroid().y, 0.6f );
	EXPECT_GT( ragdoll.GetCentroid().y, -1.5f );
}

TEST_F( MovingJointsTests, ATableHangsFromACraneByFourChains )
{
	constexpr int   kLinks  = 8;
	constexpr float kLink   = 0.4f;
	constexpr float kHeight = 2.8f;

	// Note: The table is twice as wide as the crane, so the chains lean
	const Vec3  onCrane( 0.35f, 0.0f, 0.25f );
	const Vec3  corner( 0.7f, 0.6f, 0.5f );
	const float length = kLink * kLinks;
	const float aside  = Vec3( corner.x - onCrane.x, 0.0f, corner.z - onCrane.z ).Length();
	const Vec3  center( 0.0f, kHeight - sqrtf( length * length - aside * aside ) - corner.y, 0.0f );

	AddFloor();
	PhysicsActor& crane = AddCrane( Vec3( 0.0f, kHeight, 0.0f ) );
	PhysicsActor& table = AddObject( new_unique<BoxCollider>( Vec3( 0.8f, 0.6f, 0.6f ) ), RigidTransform( center, Quat::V_Identity ), 20.0f );
	for( const float x : { -1.0f, 1.0f } )
	{
		for( const float z : { -1.0f, 1.0f } )
		{
			PhysicsActor* last = &crane;
			Vec3          top( onCrane.x * x, kHeight, onCrane.z * z );
			const Vec3    direction = Normalize( center + Vec3( corner.x * x, corner.y, corner.z * z ) - top );
			const Vec3    axis      = Normalize( Cross( Vec3::V_Up, direction ) );
			const Quat    turn      = GetQuatFromRotationVector( axis * Scalar( acosf( direction.y ) ) );
			for( int i = 0; i < kLinks; ++i )
			{
				PhysicsActor& link = AddObject( new_unique<CapsuleCollider>( 0.1f, 0.1f ), RigidTransform( top + direction * Scalar( kLink * 0.5f ), turn ) );
				AddJoint( new_unique<BallJoint>( last, 0, &link, 0, UnTransform( last->GetPose(), RigidTransform( top, turn ) ) ) );
				last = &link;
				top += direction * Scalar( kLink );
			}
			AddJoint( new_unique<BallJoint>( last, 0, &table, 0, UnTransform( last->GetPose(), RigidTransform( top, Quat::V_Identity ) ) ) );
		}
	}
	table.SetAngularVelocity( Vec3( 0.0f, 1.0f, 0.0f ) );
	RunWithCrane( crane, 30.0f, 1.0f );
	EXPECT_LT( m_MostStretched, 0.01f );

	// Note: It swings, but stays under the crane and doesn't turn over
	EXPECT_LT( table.GetCentroid().y, 0.5f );
	EXPECT_GT( table.GetPose().rotation.Rotate( Vec3::V_Up ).y, 0.7f );
	EXPECT_LT( ( table.GetCentroid() - crane.GetCentroid() ).Length(), 4.0f );
}

TEST_F( MovingJointsTests, AMotorTakesADoorToBothOfItsEnds )
{
	constexpr float kHighest = 110.0f;
	constexpr float kNearEnd = 2.0f;
	constexpr float kSpeed   = 60.0f;
	constexpr float kTorque  = 40.0f;

	AddFloor();
	const Vec3    halfSize( 0.5f, 1.0f, 0.03f );
	PhysicsActor& door  = AddObject( new_unique<BoxCollider>( halfSize ), RigidTransform( Vec3( 0.0f, -1.9f, 0.0f ), Quat::V_Identity ), 20.0f );
	HingeJoint&   hinge = AddJoint( new_unique<HingeJoint>( nullptr, 0, &door, 0, RigidTransform( Vec3( -halfSize.x, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) ) ) );
	hinge.SetRange( 0.0f, ToRadians( kHighest ) );
	hinge.SetFriction( 1.0f );

	// Note: In its way, for it to push them away
	for( int i = 0; i < 4; ++i )
	{
		const Vec3 aside = GetQuatFromEuler( Vec3( 0.0f, 25.0f + 20.0f * static_cast<float>( i ), 0.0f ) ).Rotate( Vec3( i % 2 == 0 ? 0.8f : 0.55f, 0.0f, 0.0f ) );
		AddObject( new_unique<SphereCollider>( 0.2f ), RigidTransform( Vec3( -0.5f, -2.8f, 0.0f ) + aside, Quat::V_Identity ), 2.0f );
	}

	for( int i = 0; i < 3; ++i )
	{
		hinge.SetMotor( ToRadians( kSpeed ), kTorque );
		RunSeconds( 2.5f );
		EXPECT_GT( ToDegrees( hinge.GetAngle() ), kHighest - kNearEnd );

		hinge.SetMotor( ToRadians( -kSpeed ), kTorque );
		RunSeconds( 2.5f );
		EXPECT_LT( ToDegrees( hinge.GetAngle() ), kNearEnd );
	}
}
