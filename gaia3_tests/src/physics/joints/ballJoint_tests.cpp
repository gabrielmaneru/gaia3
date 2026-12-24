#include "jointTests.h"
#include "testAsserts.h"

#include <core/physics/joints/ballJoint.h>

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/sphereCollider.h>

#include <math.h>
#include <vector>

namespace
{
RigidTransform MakePlace( const Vec3& position, const Vec3& euler = Vec3::V_Zero )
{
	return RigidTransform( position, GetQuatFromEuler( euler ) );
}

Vec3 GetMomentum( const PhysicsActor& body )
{
	return body.GetLinearVelocity() * Scalar( body.GetMass() );
}

// Note: Around the world's origin
Vec3 GetAngularMomentum( const PhysicsActor& body )
{
	const Quat axes = body.GetPose().rotation * body.GetBody().GetInertiaAxes();
	return axes.Rotate( axes.Inverse().Rotate( body.GetAngularVelocity() ) * body.GetBody().GetInertia() ) + Cross( body.GetCentroid(), GetMomentum( body ) );
}

class BallJointTests : public JointTests
{
protected:
	PhysicsActor& AddBox( const Vec3& position, BodyType type = BodyType::Dynamic )
	{
		return AddObject( new_unique<BoxCollider>( Vec3( 0.2f, 0.5f, 0.1f ) ), MakePlace( position ), 1.0f, type );
	}

	BallJoint& AddBall( PhysicsActor* first, PhysicsActor* second, const RigidTransform& place )
	{
		m_Joints.push_back( &AddJoint( MakeJointAt<BallJoint>( first, second, place ) ) );
		return *m_Joints.back();
	}

	// Note: Empties the world, for a test with several cases
	void Clear()
	{
		RemoveObjects();
		m_Joints.clear();
	}

	// Note: A chain that hangs from the world at start and goes along direction, with a weight at its end. Each link weighs 1 kg
	void AddChain( int count, const Vec3& start, const Vec3& direction, float weight = 0.0f )
	{
		constexpr float kHalfLink = 0.15f;
		const Quat      turn      = GetQuatFromRotationVector( Cross( Vec3::V_Up, direction ) * Scalar( kPi * 0.5f ) );
		PhysicsActor*   last      = nullptr;
		for( int i = 0; i < count; ++i )
		{
			const Vec3    top  = start + direction * Scalar( static_cast<float>( i ) * 2.0f * kHalfLink );
			PhysicsActor& link = AddObject( new_unique<CapsuleCollider>( 0.05f, kHalfLink - 0.05f ), RigidTransform( top + direction * Scalar( kHalfLink ), turn ) );
			AddBall( last, &link, RigidTransform( top, turn ) );
			last = &link;
		}

		if( weight > 0.0f )
		{
			constexpr float kRadius = 0.3f;
			const Vec3      end     = start + direction * Scalar( static_cast<float>( count ) * 2.0f * kHalfLink );
			PhysicsActor&   ball    = AddObject( new_unique<SphereCollider>( kRadius ), MakePlace( end + direction * Scalar( kRadius ) ), weight );
			AddBall( last, &ball, MakePlace( end ) );
		}
	}

	float GetMostStretched() const
	{
		float stretch = 0.0f;
		for( const BallJoint* joint : m_Joints )
		{
			stretch = Max( stretch, GetStretch( *joint ) );
		}
		return stretch;
	}

	float GetFastest() const
	{
		float speed = 0.0f;
		for( const PhysicsActor* object : m_Objects )
		{
			speed = Max( speed, object->GetLinearVelocity().Length() );
		}
		return speed;
	}

	std::vector<BallJoint*> m_Joints;
};
} // namespace

TEST_F( BallJointTests, APendulumSwingsWithItsPeriod )
{
	constexpr float kLength  = 1.0f;
	constexpr float kRadius  = 0.1f;
	constexpr float kAngle   = 0.2f;
	constexpr int   kPeriods = 10;

	const Vec3    start = Vec3( sinf( kAngle ), -cosf( kAngle ), 0.0f ) * Scalar( kLength );
	PhysicsActor& ball  = AddObject( new_unique<SphereCollider>( kRadius ), MakePlace( start ) );
	AddBall( nullptr, &ball, RigidTransform::V_Identity );

	// Note: Includes the inertia of the ball, and the extra time that a wide swing takes
	const float period  = 2.0f * kPi * sqrtf( ( kLength * kLength + 0.4f * kRadius * kRadius ) / ( 9.81f * kLength ) ) * ( 1.0f + kAngle * kAngle / 16.0f );
	float       time    = 0.0f;
	float       lastX   = start.x;
	int         passes  = 0;
	float       highest = start.y;
	while( passes < 2 * kPeriods && time < 60.0f )
	{
		RunSeconds( m_World.GetStepTime() );
		time += m_World.GetStepTime();
		const Vec3 place = ball.GetCentroid();
		EXPECT_NEAR( place.Length(), kLength, 0.001f );
		highest = Max( highest, place.y );
		passes += ( place.x > 0.0f ) != ( lastX > 0.0f ) ? 1 : 0;
		lastX = place.x;
	}

	// Note: The first time at the bottom is a quarter of a period after the start
	EXPECT_NEAR( time, period * ( static_cast<float>( kPeriods ) - 0.25f ), period * 0.1f );
	EXPECT_LT( highest, start.y + 0.0005f );
}

TEST_F( BallJointTests, JoinedBodiesKeepTheirMomentum )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& first  = AddBox( Vec3( 0.0f, 0.5f, 0.0f ) );
	PhysicsActor& second = AddBox( Vec3( 0.0f, -0.5f, 0.0f ) );
	BallJoint&    joint  = AddBall( &first, &second, RigidTransform::V_Identity );
	joint.SetCone( ToRadians( 40.0f ) );
	joint.SetTwist( ToRadians( -20.0f ), ToRadians( 30.0f ) );
	joint.SetFriction( 0.05f );
	first.SetLinearVelocity( Vec3( 2.0f, 0.0f, 1.0f ) );
	first.SetAngularVelocity( Vec3( 1.0f, 4.0f, 3.0f ) );
	second.SetAngularVelocity( Vec3( -3.0f, -2.0f, 0.0f ) );

	const Vec3 linear  = GetMomentum( first ) + GetMomentum( second );
	const Vec3 angular = GetAngularMomentum( first ) + GetAngularMomentum( second );
	RunSeconds( 5.0f );
	EXPECT_TRUE( IsClose( GetMomentum( first ) + GetMomentum( second ), linear, 0.001f ) );
	EXPECT_TRUE( IsClose( GetAngularMomentum( first ) + GetAngularMomentum( second ), angular, 0.03f ) );
	EXPECT_LT( GetStretch( joint ), 0.002f );
}

TEST_F( BallJointTests, AChainHoldsItsWeight )
{
	AddChain( 10, Vec3::V_Zero, Vec3::V_Down, 10.0f );
	m_Objects.back()->SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.0f ) );
	RunSeconds( 5.0f );
	EXPECT_LT( GetMostStretched(), 0.005f );
}

TEST_F( BallJointTests, AVeryHeavyWeightDoesNotShakeItsChain )
{
	AddChain( 10, Vec3::V_Zero, Vec3::V_Down, 100.0f );
	RunSeconds( 10.0f );
	EXPECT_LT( GetMostStretched(), 0.03f );
	EXPECT_LT( GetFastest(), 0.01f );
}

// Note: The chain would break if each direction of a joint was solved on its own
TEST_F( BallJointTests, AVeryHeavyWeightCanSwingOnAChain )
{
	AddChain( 10, Vec3::V_Zero, Vec3::V_Right, 100.0f );
	RunSeconds( 10.0f );
	EXPECT_LT( GetMostStretched(), 0.1f );
	EXPECT_LT( GetFastest(), 15.0f );
}

TEST_F( BallJointTests, AChainComesToRestOnTheFloor )
{
	AddObject( new_unique<BoxCollider>( Vec3( 10.0f, 0.5f, 10.0f ) ), MakePlace( Vec3( 0.0f, -1.5f, 0.0f ) ), 1.0f, BodyType::Static );
	AddChain( 12, Vec3::V_Zero, Vec3::V_Right );
	RemoveJoint( *m_Joints.front() );
	m_Joints.erase( m_Joints.begin() );
	RunSeconds( 8.0f );
	EXPECT_LT( GetMostStretched(), 0.002f );
	EXPECT_LT( GetFastest(), 0.02f );
	for( const Contact& contact : m_World.GetContacts() )
	{
		EXPECT_LT( contact.manifold.GetDepth(), 0.002f );
	}
}

TEST_F( BallJointTests, StaysInsideItsConeWhenHit )
{
	constexpr float kCone = 0.5f;

	m_World.SetGravity( Vec3::V_Zero );
	for( int i = 0; i < 8; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3    place( static_cast<float>( i ) * 5.0f, 0.0f, 0.0f );
		const Vec3    push  = GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ) * 45.0f, 0.0f ) ).Rotate( Vec3( 2.0f, 0.0f, 0.0f ) );
		PhysicsActor& arm   = AddBox( place + Vec3( 0.0f, -0.5f, 0.0f ) );
		BallJoint&    joint = AddBall( nullptr, &arm, MakePlace( place ) );
		joint.SetCone( kCone );
		arm.ApplyImpulseAt( push, place + Vec3( 0.0f, -1.0f, 0.0f ) );

		float widest = 0.0f;
		for( int step = 0; step < 120; ++step )
		{
			RunSeconds( m_World.GetStepTime() );
			widest = Max( widest, joint.GetLean() );
			EXPECT_LT( GetStretch( joint ), 0.005f );
		}
		EXPECT_GT( widest, kCone * 0.95f );
		EXPECT_LT( widest, kCone + ToRadians( 1.0f ) );
	}
}

// Note: The middle of the cone is the axis of the first frame, 40 degrees away from where the arm hangs
TEST_F( BallJointTests, AConeCanLeanToOneSide )
{
	PhysicsActor& arm   = AddBox( Vec3( 0.0f, -0.5f, 0.0f ) );
	BallJoint&    joint = AddBall( nullptr, &arm, RigidTransform::V_Identity );
	joint.SetFirstFrame( MakePlace( Vec3::V_Zero, Vec3( 0.0f, 0.0f, 40.0f ) ) );
	joint.SetCone( ToRadians( 10.0f ) );
	joint.SetFriction( 0.5f );
	RunSeconds( 5.0f );
	EXPECT_NEAR( ToDegrees( joint.GetLean() ), 10.0f, 0.5f );

	// Note: The arm stops at the side of the cone that is nearest to down
	EXPECT_NEAR( arm.GetCentroid().x, 0.5f * sinf( ToRadians( 30.0f ) ), 0.01f );
}

TEST_F( BallJointTests, StaysInsideItsTwistAlsoWhileItLeans )
{
	constexpr float kLowest  = -0.3f;
	constexpr float kHighest = 0.8f;

	m_World.SetGravity( Vec3::V_Zero );
	for( const float lean : { 0.0f, 60.0f } )
	{
		for( const float spin : { -8.0f, 8.0f } )
		{
			SCOPED_TRACE( testing::Message() << lean << " " << spin );
			PhysicsActor& arm   = AddBox( Vec3( 0.0f, -0.5f, 0.0f ) );
			BallJoint&    joint = AddBall( nullptr, &arm, RigidTransform::V_Identity );
			joint.SetTwist( kLowest, kHighest );
			const Quat turn = GetQuatFromEuler( Vec3( lean, 0.0f, 0.0f ) );
			arm.SetInterpolatedPose( RigidTransform( turn.Rotate( Vec3( 0.0f, -0.5f, 0.0f ) ), turn ) );
			arm.SetAngularVelocity( turn.Rotate( Vec3( 0.0f, spin, 0.0f ) ) );

			float lowest  = 0.0f;
			float highest = 0.0f;
			for( int step = 0; step < 60; ++step )
			{
				RunSeconds( m_World.GetStepTime() );
				lowest  = Min( lowest, joint.GetTwist() );
				highest = Max( highest, joint.GetTwist() );
			}
			EXPECT_GT( lowest, kLowest - ToRadians( 1.0f ) );
			EXPECT_LT( highest, kHighest + ToRadians( 1.0f ) );
			EXPECT_TRUE( spin < 0.0f ? lowest < kLowest * 0.95f : highest > kHighest * 0.95f );
			Clear();
		}
	}
}

TEST_F( BallJointTests, ItsFrictionHoldsUpToItsTorque )
{
	constexpr float kFriction = 2.0f;

	m_World.SetGravity( Vec3::V_Zero );
	for( const Vec3& direction : { Vec3::V_Right, Vec3::V_Up, Normalize( Vec3::V_One ) } )
	{
		for( const float share : { 0.95f, 1.1f } )
		{
			SCOPED_TRACE( testing::Message() << direction.x << " " << direction.y << " " << share );
			PhysicsActor& ball  = AddObject( new_unique<SphereCollider>( 0.5f ), RigidTransform::V_Identity );
			BallJoint&    joint = AddBall( nullptr, &ball, RigidTransform::V_Identity );
			joint.SetFriction( kFriction );
			for( int step = 0; step < 60; ++step )
			{
				ball.AddTorque( direction * Scalar( kFriction * share ) );
				RunSeconds( m_World.GetStepTime() );
			}

			const float inertia = ball.GetBody().GetInertia().x;
			EXPECT_NEAR( ball.GetAngularVelocity().Length(), Max( share - 1.0f, 0.0f ) * kFriction / inertia, 0.02f );
			Clear();
		}
	}
}

TEST_F( BallJointTests, JoinedBodiesOnlyCollideWhenItSaysSo )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& first  = AddObject( new_unique<SphereCollider>( 0.5f ), MakePlace( Vec3( -0.2f, 0.0f, 0.0f ) ) );
	PhysicsActor& second = AddObject( new_unique<SphereCollider>( 0.5f ), MakePlace( Vec3( 0.2f, 0.0f, 0.0f ) ) );
	BallJoint&    joint  = AddBall( &first, &second, RigidTransform::V_Identity );
	RunSeconds( 1.0f );
	EXPECT_TRUE( m_World.GetPairs().empty() );
	EXPECT_NEAR( second.GetCentroid().x, 0.2f, 1e-4f );

	joint.SetBodiesCollide( true );
	RunSeconds( m_World.GetStepTime() );
	EXPECT_EQ( m_World.GetPairs().size(), 1u );

	joint.SetBodiesCollide( false );
	RemoveJoint( joint );
	EXPECT_TRUE( m_World.GetJoints().empty() );
	RunSeconds( 1.0f );
	EXPECT_GT( second.GetCentroid().x - first.GetCentroid().x, 0.95f );
}

TEST_F( BallJointTests, RemovingABodyRemovesItsJoints )
{
	AddChain( 3, Vec3::V_Zero, Vec3::V_Down );
	m_World.DestroyActor( m_Objects[1] );
	EXPECT_EQ( m_World.GetJoints(), std::vector<Joint*>{ m_Joints[0] } );
	RunSeconds( 1.0f );
	EXPECT_NEAR( m_Objects[0]->GetCentroid().y, -0.15f, 0.01f );
	EXPECT_LT( m_Objects[2]->GetCentroid().y, -4.0f );
}

TEST_F( BallJointTests, FollowsAKinematicBodyAndStaysOnAStaticOne )
{
	PhysicsActor& post   = AddBox( Vec3( 0.0f, 0.5f, 5.0f ), BodyType::Static );
	PhysicsActor& still  = AddBox( Vec3( 0.0f, -0.5f, 5.0f ) );
	PhysicsActor& hand   = AddBox( Vec3( 0.0f, 0.5f, 0.0f ), BodyType::Kinematic );
	PhysicsActor& hangs  = AddBox( Vec3( 0.0f, -0.5f, 0.0f ) );
	BallJoint&    onPost = AddBall( &post, &still, MakePlace( Vec3( 0.0f, 0.0f, 5.0f ) ) );
	BallJoint&    onHand = AddBall( &hand, &hangs, RigidTransform::V_Identity );
	post.SetLinearVelocity( Vec3( 5.0f, 0.0f, 0.0f ) );
	hand.SetLinearVelocity( Vec3( 2.0f, 0.0f, 0.0f ) );
	hangs.SetLinearVelocity( Vec3( 2.0f, 0.0f, 0.0f ) );
	RunSeconds( 3.0f );
	EXPECT_TRUE( IsClose( still.GetCentroid(), Vec3( 0.0f, -0.5f, 5.0f ), 0.002f ) );
	EXPECT_TRUE( IsClose( hand.GetCentroid(), Vec3( 6.0f, 0.5f, 0.0f ), 0.002f ) );
	EXPECT_TRUE( IsClose( hangs.GetCentroid(), Vec3( 6.0f, -0.5f, 0.0f ), 0.005f ) );
	EXPECT_LT( GetStretch( onPost ), 0.002f );
	EXPECT_LT( GetStretch( onHand ), 0.002f );
}

TEST_F( BallJointTests, NothingBreaksWithoutAnythingToPush )
{
	PhysicsActor& post   = AddBox( Vec3( 0.0f, 0.5f, 5.0f ), BodyType::Static );
	PhysicsActor& hand   = AddBox( Vec3( 0.0f, -0.5f, 5.0f ), BodyType::Kinematic );
	PhysicsActor& locked = AddBox( Vec3( 0.0f, -0.5f, 0.0f ) );
	locked.SetLockedRotation( true, true, true );
	AddBall( &post, &hand, MakePlace( Vec3( 0.0f, 0.0f, 5.0f ) ) );
	BallJoint& joint = AddBall( nullptr, &locked, RigidTransform::V_Identity );
	for( BallJoint* ball : m_Joints )
	{
		ball->SetCone( 0.2f );
		ball->SetTwist( 0.1f, 0.2f );
		ball->SetFriction( 1.0f );
	}
	locked.SetLinearVelocity( Vec3( 3.0f, 0.0f, 0.0f ) );
	RunSeconds( 1.0f );
	EXPECT_TRUE( IsClose( hand.GetCentroid(), Vec3( 0.0f, -0.5f, 5.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( locked.GetCentroid(), Vec3( 0.0f, -0.5f, 0.0f ), 0.002f ) );
	EXPECT_EQ( locked.GetAngularVelocity(), Vec3::V_Zero );
	EXPECT_LT( GetStretch( joint ), 0.002f );
}

TEST_F( BallJointTests, ABodyPutFarAwayComesBackWithoutFlyingOff )
{
	PhysicsActor& arm   = AddBox( Vec3( 0.0f, -0.5f, 0.0f ) );
	BallJoint&    joint = AddBall( nullptr, &arm, RigidTransform::V_Identity );
	arm.SetInterpolatedPose( MakePlace( Vec3( 2.0f, 1.0f, 0.0f ) ) );
	float fastest = 0.0f;
	for( int step = 0; step < 300; ++step )
	{
		RunSeconds( m_World.GetStepTime() );
		fastest = Max( fastest, arm.GetLinearVelocity().Length() );
	}
	EXPECT_LT( GetStretch( joint ), 0.003f );
	EXPECT_LT( fastest, 15.0f );
}

TEST_F( BallJointTests, AJointFarFromTheOriginHoldsAsWell )
{
	// Note: The world can be on either side of the joint
	for( const bool bWorldIsFirst : { true, false } )
	{
		float stretch[2] = {};
		for( const bool bFar : { false, true } )
		{
			RemoveObjects();
			const RigidTransform hook( bFar ? Vec3( 8192.0f, 4.0f, -8192.0f ) : Vec3( 0.0f, 4.0f, 0.0f ), Quat::V_Identity );
			PhysicsActor&        ball  = AddObject( new_unique<SphereCollider>( 0.25f ), RigidTransform( hook.position + Vec3( 1.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
			Joint&               joint = m_Objects[0]->AddJoint( MakeJointAt<BallJoint>( bWorldIsFirst ? nullptr : &ball, bWorldIsFirst ? &ball : nullptr, hook ) );
			for( int i = 0; i < 120; ++i )
			{
				m_World.Update( m_World.GetStepTime() );
				stretch[bFar] = Max( stretch[bFar], joint.GetStretch().Length() );
			}
		}
		EXPECT_LT( stretch[true], stretch[false] + 2e-3f );
	}
}

TEST_F( BallJointTests, AJointIsTheSameWhereverItsActorIs )
{
	const RigidTransform place( Vec3( 0.0f, 0.5f, 0.0f ), GetQuatFromEuler( Vec3( 30.0f, 0.0f, 10.0f ) ) );
	RigidTransform       frame;
	for( const bool bFar : { false, true } )
	{
		RemoveObjects();
		const RigidTransform pose( bFar ? Vec3( 8192.3f, 4.1f, -8192.7f ) : Vec3::V_Zero, bFar ? GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) : Quat::V_Identity );
		PhysicsActor&        actor = AddObject( new_unique<SphereCollider>( 0.25f ), pose );
		const BallJoint&     joint = actor.AddJoint( new_unique<BallJoint>( nullptr, 0, &actor, 0, place ) );
		EXPECT_LT( joint.GetStretch().Length(), 1e-3f );
		EXPECT_TRUE( !bFar || joint.GetSecondFrame() == frame );
		frame = joint.GetSecondFrame();
	}
}
