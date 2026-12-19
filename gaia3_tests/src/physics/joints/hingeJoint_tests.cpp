#include "jointTests.h"
#include "testAsserts.h"

#include <physics/joints/hingeJoint.h>

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>

namespace
{
constexpr float kDoorMass = 2.0f;
const Vec3      kDoorHalfSize( 0.5f, 1.0f, 0.05f );

// Note: How hard the door is to turn around its side
constexpr float kDoorInertia = kDoorMass * ( ( 1.0f + 0.1f * 0.1f ) / 12.0f + 0.25f );

// Note: How far apart the axes of both are, in radians
float GetLean( const Joint& joint )
{
	const Vec3 first  = joint.GetFirstPlace().rotation.Rotate( Vec3::V_Right );
	const Vec3 second = joint.GetSecondPlace().rotation.Rotate( Vec3::V_Right );
	return atan2f( Cross( first, second ).Length(), first.Dot( second ) );
}

class HingeJointTests : public JointTests
{
protected:
	// Note: The door goes to the right from the origin, and turns around axis
	HingeJoint& AddDoor( const Vec3& axis, RigidBody* first = nullptr )
	{
		// Note: The ones that take X to each axis
		const Quat turn = axis == Vec3::V_Up ? GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) : GetQuatFromEuler( Vec3( 0.0f, -90.0f, 0.0f ) );
		m_Door          = &AddObject( new_unique<BoxCollider>( kDoorHalfSize ), RigidTransform( Vec3( kDoorHalfSize.x, 0.0f, 0.0f ), Quat::V_Identity ), kDoorMass );
		m_Hinge         = new_unique<HingeJoint>( first, m_Door, RigidTransform( Vec3::V_Zero, turn ) );
		m_World.AddJoint( m_Hinge.get() );
		return *m_Hinge;
	}

	RigidBody*         m_Door = nullptr;
	unique<HingeJoint> m_Hinge;
};
} // namespace

TEST_F( HingeJointTests, OnlyTurnsAroundItsAxis )
{
	m_World.SetGravity( Vec3::V_Zero );
	HingeJoint& hinge = AddDoor( Vec3::V_Up );
	m_Door->ApplyImpulseAt( Vec3( 1.0f, 5.0f, 2.0f ), Vec3( 1.0f, 1.0f, 0.0f ) );
	for( int step = 0; step < 300; ++step )
	{
		RunSeconds( m_World.GetStepTime() );
		EXPECT_LT( GetStretch( hinge ), 0.003f );
		EXPECT_LT( GetLean( hinge ), ToRadians( 1.0f ) );
	}

	// Note: And it still turns as fast as the part of the push around its axis says
	const Vec3 turn = m_Door->GetAngularVelocity();
	EXPECT_NEAR( turn.y, -2.0f / kDoorInertia, 0.3f );
	EXPECT_NEAR( turn.x, 0.0f, 0.02f );
	EXPECT_NEAR( turn.z, 0.0f, 0.02f );
}

TEST_F( HingeJointTests, HoldsADoorUp )
{
	HingeJoint& hinge = AddDoor( Vec3::V_Up );
	RunSeconds( 5.0f );
	EXPECT_LT( GetStretch( hinge ), 0.001f );
	EXPECT_LT( GetLean( hinge ), ToRadians( 0.1f ) );
	EXPECT_NEAR( hinge.GetAngle(), 0.0f, 0.001f );
}

TEST_F( HingeJointTests, StaysInsideItsRangeWhenHit )
{
	struct Range
	{
		float lowest;
		float highest;
	};

	// Note: The last ones go past half a turn
	m_World.SetGravity( Vec3::V_Zero );
	for( const Range& range : { Range{ -30.0f, 110.0f }, Range{ 0.0f, 145.0f }, Range{ -20.0f, 250.0f }, Range{ -300.0f, 10.0f } } )
	{
		for( const float spin : { -6.0f, 6.0f } )
		{
			SCOPED_TRACE( testing::Message() << range.lowest << " " << range.highest << " " << spin );
			HingeJoint& hinge = AddDoor( Vec3::V_Up );
			hinge.SetRange( ToRadians( range.lowest ), ToRadians( range.highest ) );
			m_Door->SetAngularVelocity( Vec3( 0.0f, spin, 0.0f ) );
			m_Door->SetLinearVelocity( Vec3( 0.0f, 0.0f, -spin * kDoorHalfSize.x ) );
			float lowest  = 0.0f;
			float highest = 0.0f;
			for( int step = 0; step < 120; ++step )
			{
				RunSeconds( m_World.GetStepTime() );
				lowest  = Min( lowest, ToDegrees( hinge.GetAngle() ) );
				highest = Max( highest, ToDegrees( hinge.GetAngle() ) );
			}
			EXPECT_GT( lowest, range.lowest - 1.0f );
			EXPECT_LT( highest, range.highest + 1.0f );

			// Note: It hit one end and bounced back a little
			EXPECT_TRUE( spin < 0.0f ? lowest < range.lowest + 1.0f : highest > range.highest - 1.0f );
			EXPECT_LT( m_Door->GetAngularVelocity().Length(), 0.2f * fabsf( spin ) );
			RemoveObjects();
		}
	}
}

TEST_F( HingeJointTests, AMotorReachesItsSpeedAsSoonAsItsTorqueCan )
{
	constexpr float kSpeed  = -3.0f;
	constexpr float kTorque = 1.0f;
	constexpr float kTime   = -kSpeed * kDoorInertia / kTorque;

	m_World.SetGravity( Vec3::V_Zero );
	AddDoor( Vec3::V_Up ).SetMotor( kSpeed, kTorque );
	RunSeconds( kTime * 0.5f );
	EXPECT_NEAR( m_Door->GetAngularVelocity().y, kSpeed * 0.5f, 0.06f );
	RunSeconds( kTime * 0.45f );
	EXPECT_GT( m_Door->GetAngularVelocity().y, kSpeed * 0.98f );
	RunSeconds( kTime * 0.15f );
	EXPECT_NEAR( m_Door->GetAngularVelocity().y, kSpeed, 0.01f );
	RunSeconds( 5.0f );
	EXPECT_NEAR( m_Door->GetAngularVelocity().y, kSpeed, 0.01f );
}

TEST_F( HingeJointTests, AMotorOnlyLiftsWhatItsTorqueCan )
{
	constexpr float kSpeed = 1.0f;
	const float     weight = kDoorMass * 9.81f * kDoorHalfSize.x;

	HingeJoint& strong = AddDoor( Vec3::V_Back );
	strong.SetMotor( kSpeed, weight * 1.5f );
	RunSeconds( 1.0f );
	EXPECT_NEAR( m_Door->GetAngularVelocity().z, kSpeed, 0.01f );
	EXPECT_GT( strong.GetAngle(), 0.8f );
	RemoveObjects();

	HingeJoint& weak = AddDoor( Vec3::V_Back );
	weak.SetMotor( kSpeed, weight * 0.8f );
	float highest = -kPi;
	for( int step = 0; step < 300; ++step )
	{
		RunSeconds( m_World.GetStepTime() );
		highest = Max( highest, weak.GetAngle() );
	}
	EXPECT_LT( highest, 0.001f );
}

TEST_F( HingeJointTests, ItsFrictionHoldsUpToItsTorque )
{
	const float weight = kDoorMass * 9.81f * kDoorHalfSize.x;

	HingeJoint& stiff = AddDoor( Vec3::V_Back );
	stiff.SetFriction( weight * 1.05f );
	RunSeconds( 3.0f );
	EXPECT_NEAR( stiff.GetAngle(), 0.0f, 0.01f );
	RemoveObjects();

	HingeJoint& loose = AddDoor( Vec3::V_Back );
	loose.SetFriction( weight * 0.9f );
	RunSeconds( 1.0f );
	EXPECT_LT( loose.GetAngle(), -0.2f );
	RemoveObjects();

	// Note: The weight of a door across its axis doesn't use its friction up
	HingeJoint& door = AddDoor( Vec3::V_Up );
	door.SetFriction( 1.0f );
	for( int step = 0; step < 60; ++step )
	{
		m_Door->AddTorque( Vec3( 0.0f, 0.95f, 0.0f ) );
		RunSeconds( m_World.GetStepTime() );
	}
	EXPECT_NEAR( door.GetAngle(), 0.0f, 0.001f );
}

TEST_F( HingeJointTests, AMotorBetweenTwoBodiesKeepsTheirMomentum )
{
	m_World.SetGravity( Vec3::V_Zero );
	RigidBody& frame = AddObject( new_unique<BoxCollider>( kDoorHalfSize ), RigidTransform( Vec3( -kDoorHalfSize.x, 0.0f, 0.0f ), Quat::V_Identity ), kDoorMass );
	AddDoor( Vec3::V_Up, &frame ).SetMotor( 2.0f, 5.0f );
	RunSeconds( 2.0f );
	EXPECT_NEAR( m_Door->GetAngularVelocity().y, 1.0f, 0.02f );
	EXPECT_NEAR( frame.GetAngularVelocity().y, -1.0f, 0.02f );
	EXPECT_TRUE( IsClose( m_Door->GetLinearVelocity() + frame.GetLinearVelocity(), Vec3::V_Zero, 0.001f ) );
}

TEST_F( HingeJointTests, NothingBreaksWithALockedRotation )
{
	HingeJoint& hinge = AddDoor( Vec3::V_Up );
	hinge.SetRange( 0.1f, 0.2f );
	hinge.SetMotor( 1.0f, 5.0f );
	hinge.SetFriction( 1.0f );
	m_Door->SetLockedRotation( true, true, true );
	RunSeconds( 1.0f );
	EXPECT_EQ( m_Door->GetAngularVelocity(), Vec3::V_Zero );
	EXPECT_LT( GetStretch( hinge ), 0.002f );
}

// Note: Its axis the opposite way is as far as it can be, and has no side to come back by
TEST_F( HingeJointTests, ComesBackFromItsAxisTheOppositeWay )
{
	m_World.SetGravity( Vec3::V_Zero );
	HingeJoint& hinge = AddDoor( Vec3::V_Up );
	m_Door->Place( RigidTransform( Vec3( -kDoorHalfSize.x, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 180.0f ) ) ) );
	RunSeconds( 5.0f );
	EXPECT_LT( GetStretch( hinge ), 0.003f );
	EXPECT_LT( GetLean( hinge ), ToRadians( 1.0f ) );
}
