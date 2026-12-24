#include "testActors.h"
#include "testAsserts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

#include <gtest/gtest.h>

#include <math.h>

namespace
{
class CountingEntity : public TestPhysicsEntity
{
public:
	void SetPoseFromPhysics( const RigidTransform& pose ) override { ++changedCount; }

	int changedCount = 0;
};

class PhysicsWorldTests : public testing::Test
{
protected:
	void SetUp() override { m_Actor.SetEntity( &m_Entity ); }

	void RunFrames( int count, float frameTime )
	{
		for( int i = 0; i < count; ++i )
		{
			m_World.Update( frameTime );
		}
	}

	static constexpr float kStep = 1.0f / PhysicsWorld::kDefaultStepRate;

	// Note: The body has no collider
	PhysicsWorld   m_World;
	PhysicsActor&  m_Actor = *m_World.CreateActor();
	PhysicsActor&  m_Body  = m_Actor;
	CountingEntity m_Entity;
};

void SetMassAndInertia( PhysicsActor& body, float mass, const Vec3& inertia )
{
	MassProperties properties;
	properties.inertia = inertia * Scalar( 1.0f / mass );
	SetMassProperties( body, mass, properties );
}

Vec3 GetAngularMomentum( const PhysicsActor& body )
{
	const Quat axes = body.GetPose().rotation * body.GetBody().GetInertiaAxes();
	return axes.Rotate( axes.Inverse().Rotate( body.GetAngularVelocity() ) * body.GetBody().GetInertia() );
}
} // namespace

TEST_F( PhysicsWorldTests, FallsAsGravitySays )
{
	constexpr int kSteps = 60;
	m_Body.SetLinearVelocity( Vec3( 2.0f, 0.0f, 0.0f ) );
	RunFrames( kSteps, kStep );

	// Note: The exact fall after a time, plus the extra from moving each substep with the velocity at its end
	const float gravity = m_World.GetGravity().y;
	const float time    = kSteps * kStep;
	const float substep = kStep / static_cast<float>( m_World.GetSolverSettings().substeps );
	EXPECT_NEAR( m_Body.GetCentroid().x, 2.0f * time, 1e-3f );
	EXPECT_NEAR( m_Body.GetCentroid().y, gravity * time * time * 0.5f + gravity * time * substep * 0.5f, 1e-3f );
	EXPECT_NEAR( m_Body.GetLinearVelocity().y, gravity * time, 1e-3f );
}

TEST_F( PhysicsWorldTests, AKinematicBodyMovesAtItsVelocityOnly )
{
	m_Body.SetBodyType( BodyType::Kinematic );
	m_Body.SetLinearVelocity( Vec3( 0.0f, 0.0f, 3.0f ) );
	m_Body.SetAngularVelocity( Vec3( 0.0f, ToRadians( 90.0f ), 0.0f ) );
	SetMassAndInertia( m_Body, 1.0f, Vec3( 1.0f, 2.0f, 3.0f ) );
	for( int i = 0; i < 60; ++i )
	{
		m_Body.AddForce( Vec3( 100.0f, 0.0f, 0.0f ) );
		m_Body.AddTorque( Vec3( 100.0f, 0.0f, 0.0f ) );
		m_Body.ApplyImpulseAt( Vec3( 100.0f, 0.0f, 0.0f ), Vec3::V_Up );
		m_World.Update( kStep );
	}

	EXPECT_TRUE( IsClose( m_Body.GetCentroid(), Vec3( 0.0f, 0.0f, 3.0f ), 1e-3f ) );
	EXPECT_TRUE( IsClose( m_Body.GetPose().rotation.Rotate( Vec3::V_Right ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ).Rotate( Vec3::V_Right ), 1e-3f ) );
}

TEST_F( PhysicsWorldTests, AStaticBodyStays )
{
	m_Body.SetBodyType( BodyType::Static );
	m_Body.SetLinearVelocity( Vec3::V_One );
	m_Body.AddForce( Vec3::V_One );
	RunFrames( 10, kStep );

	EXPECT_TRUE( m_Body.GetCentroid() == Vec3::V_Zero );
	EXPECT_EQ( m_Entity.changedCount, 0 );
}

// Note: The time left from a slower step can be one or more of the new steps, so a frame without time can step
TEST_F( PhysicsWorldTests, AFasterRateCanStepWithoutAnyTimePassing )
{
	m_World.SetStepRate( 60 );
	m_World.Update( 1.9f / 60.0f );
	m_World.SetStepRate( 240 );
	m_World.Update( 0.0f );
	EXPECT_LT( m_Body.GetLinearVelocity().y, 0.0f );
	EXPECT_GT( m_Body.GetLinearVelocity().y, -1.0f );
	EXPECT_LT( m_Body.GetCentroid().y, 0.0f );
}

TEST_F( PhysicsWorldTests, StepsTheSameWhateverTheFrames )
{
	PhysicsWorld  otherWorld;
	PhysicsActor& other = *otherWorld.CreateActor();

	// Note: One second in short and in long frames. It is half a step longer, so rounding can't lose the last step
	RunFrames( 240, 1.0f / 240.0f );
	m_World.Update( kStep * 0.5f );
	for( int i = 0; i < 20; ++i )
	{
		otherWorld.Update( 0.05f );
	}
	otherWorld.Update( kStep * 0.5f );

	EXPECT_TRUE( m_Body.GetCentroid() == other.GetCentroid() );
	EXPECT_TRUE( m_Body.GetLinearVelocity() == other.GetLinearVelocity() );
}

TEST_F( PhysicsWorldTests, MeasuresOnlyUpdatesThatTakeAStep )
{
	m_World.Update( kStep * 0.5f );
	EXPECT_EQ( m_World.Editor_GetStepCost(), 0.0f );

	m_World.Update( kStep );
	EXPECT_GT( m_World.Editor_GetStepCost(), 0.0f );
}

TEST_F( PhysicsWorldTests, TellsABodyItMovedOnceAFrame )
{
	m_World.Update( kStep * 0.5f );
	EXPECT_EQ( m_Entity.changedCount, 0 );

	m_World.Update( kStep * 4.0f );
	EXPECT_EQ( m_Entity.changedCount, 1 );

	m_World.DestroyActor( &m_Actor );
	m_World.Update( kStep );
	EXPECT_EQ( m_Entity.changedCount, 1 );
}

// Note: A force that cancels gravity, added once a frame, has to hold the body at any frame rate
TEST_F( PhysicsWorldTests, AForceAddedEachFramePushesTheSameAtAnyFrameRate )
{
	for( const float frameTime : { 1.0f / 240.0f, 1.0f / 144.0f, kStep, 1.0f / 30.0f, 0.1f } )
	{
		PhysicsWorld  world;
		PhysicsActor& body = *world.CreateActor();
		SetMassAndInertia( body, 2.0f, Vec3::V_One );
		for( float time = 0.0f; time < 2.0f; time += frameTime )
		{
			body.AddForce( -world.GetGravity() * Scalar( body.GetMass() ) );
			world.Update( frameTime );
		}

		EXPECT_TRUE( IsClose( body.GetCentroid(), Vec3::V_Zero, 1e-3f ) ) << frameTime;
	}
}

TEST_F( PhysicsWorldTests, FallsTheSameAtAnyStepRate )
{
	for( const u32 rate : { 60u, 144u, 240u } )
	{
		PhysicsWorld  world;
		PhysicsActor& body = *world.CreateActor();
		world.SetStepRate( rate );
		EXPECT_FLOAT_EQ( world.GetStepTime(), 1.0f / static_cast<float>( rate ) );

		// Note: Half a step longer, so rounding can't lose the last step
		for( int i = 0; i < 60; ++i )
		{
			world.Update( 1.0f / 60.0f );
		}
		world.Update( world.GetStepTime() * 0.5f );

		const float gravity = world.GetGravity().y;
		const float substep = world.GetStepTime() / static_cast<float>( world.GetSolverSettings().substeps );
		EXPECT_NEAR( body.GetLinearVelocity().y, gravity, 1e-3f ) << rate;
		EXPECT_NEAR( body.GetCentroid().y, gravity * 0.5f * ( 1.0f + substep ), 1e-3f ) << rate;
	}
}

TEST_F( PhysicsWorldTests, ALongFrameSlowsBodiesDown )
{
	m_Body.SetBodyType( BodyType::Kinematic );
	m_Body.SetLinearVelocity( Vec3::V_Right );
	m_World.SetStepRate( 240 );
	m_World.Update( 1.0f );
	EXPECT_NEAR( m_Body.GetCentroid().x, 0.05f, 1.0f / 240.0f );
}

TEST_F( PhysicsWorldTests, IsDrawnMovingEvenlyWithUnevenFrames )
{
	m_Body.SetBodyType( BodyType::Kinematic );
	m_Body.SetLinearVelocity( Vec3::V_Right );
	m_Body.SetAngularVelocity( Vec3::V_Up );

	// Note: It is always drawn one step behind the time that has passed
	float time = 0.0f;
	for( const float frameTime : { 0.018f, 0.004f, 0.021f, 0.016f, 0.007f, 0.007f, 0.033f, 0.001f, 0.016f } )
	{
		m_World.Update( frameTime );
		time += frameTime;

		const RigidTransform& drawn = m_Body.GetInterpolatedPose();
		EXPECT_NEAR( drawn.position.x, time - kStep, 1e-5f ) << time;
		EXPECT_NEAR( drawn.rotation.Dot( GetQuatFromRotationVector( Vec3( 0.0f, time - kStep, 0.0f ) ) ), 1.0f, 1e-6f ) << time;
	}

	// Note: Once the body stops, it is drawn where it is
	m_Body.SetLinearVelocity( Vec3::V_Zero );
	m_Body.SetAngularVelocity( Vec3::V_Zero );
	m_World.Update( kStep );
	EXPECT_TRUE( m_Body.GetInterpolatedPose().position == m_Body.GetCentroid() );
	const int changedCount = m_Entity.changedCount;
	m_World.Update( kStep );
	EXPECT_EQ( m_Entity.changedCount, changedCount );
}

TEST_F( PhysicsWorldTests, PlacingABodyKeepsItAsFarAhead )
{
	m_Body.SetBodyType( BodyType::Kinematic );
	m_Body.SetLinearVelocity( Vec3::V_Right );
	m_World.Update( kStep * 1.25f );
	const Vec3 ahead = m_Body.GetCentroid() - m_Body.GetInterpolatedPose().position;
	EXPECT_NEAR( ahead.x, kStep * 0.75f, 1e-6f );

	const Vec3 place( 0.0f, 10.0f, 0.0f );
	m_Body.SetInterpolatedPose( RigidTransform( place, GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	EXPECT_TRUE( m_Body.GetInterpolatedPose().position == place );
	EXPECT_TRUE( IsClose( m_Body.GetCentroid(), place + ahead, 1e-6f ) );

	m_World.Update( kStep * 0.5f );
	EXPECT_TRUE( IsClose( m_Body.GetInterpolatedPose().position, place + Vec3( kStep * 0.5f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST_F( PhysicsWorldTests, ResettingForgetsTheTimeLeft )
{
	m_World.Update( kStep * 0.75f );
	m_World.DestroyActor( &m_Actor );
	m_World.Reset();
	m_World.CreateActor()->SetEntity( &m_Entity );
	m_World.Update( kStep * 0.75f );
	EXPECT_EQ( m_Entity.changedCount, 0 );
}

TEST_F( PhysicsWorldTests, ResettingAssertsForAnActorLeftBehind )
{
	ExpectAsserts expected( 1 );
	m_World.Reset();
}

TEST_F( PhysicsWorldTests, AForceOffCenterAlsoTurns )
{
	m_World.SetGravity( Vec3::V_Zero );
	SetMassAndInertia( m_Body, 2.0f, Vec3( 1.0f, 1.0f, 4.0f ) );
	m_Body.AddForceAt( Vec3( 0.0f, 6.0f, 0.0f ), Vec3( 2.0f, 0.0f, 0.0f ) );
	m_World.Update( kStep );

	EXPECT_TRUE( IsClose( m_Body.GetLinearVelocity(), Vec3( 0.0f, 3.0f * kStep, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( m_Body.GetAngularVelocity(), Vec3( 0.0f, 0.0f, 3.0f * kStep ), 1e-5f ) );
}

TEST_F( PhysicsWorldTests, AnImpulseOffCenterMovesThePointItHits )
{
	m_Body.SetInterpolatedPose( RigidTransform( Vec3( 5.0f, 0.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) ) ) );
	SetMassAndInertia( m_Body, 2.0f, Vec3( 4.0f, 1.0f, 1.0f ) );
	const Vec3 point( 7.0f, 0.0f, 0.0f );
	m_Body.ApplyImpulseAt( Vec3( 0.0f, 4.0f, 0.0f ), point );

	// Note: After a quarter turn, the world's Z is the body's X, which has the largest inertia
	EXPECT_TRUE( IsClose( m_Body.GetLinearVelocity(), Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( m_Body.GetAngularVelocity(), Vec3( 0.0f, 0.0f, 2.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( m_Body.GetVelocityAt( point ), Vec3( 0.0f, 6.0f, 0.0f ), 1e-5f ) );
}

// Note: Spins around its middle axis, which makes it tip over again and again
TEST_F( PhysicsWorldTests, TumblingKeepsTheAngularMomentumAndEnergy )
{
	m_World.SetGravity( Vec3::V_Zero );
	SetMassAndInertia( m_Body, 1.0f, Vec3( 1.0f, 2.0f, 3.0f ) );
	m_Body.SetAngularVelocity( Vec3( 0.01f, 5.0f, 0.0f ) );
	const Vec3  momentum = GetAngularMomentum( m_Body );
	const float energy   = momentum.Dot( m_Body.GetAngularVelocity() );

	float lowestUp = 1.0f;
	for( int i = 0; i < 600; ++i )
	{
		m_World.Update( kStep );
		lowestUp = fminf( lowestUp, m_Body.GetPose().rotation.Rotate( Vec3::V_Up ).y );
	}

	EXPECT_LT( lowestUp, -0.9f );
	EXPECT_TRUE( IsClose( GetAngularMomentum( m_Body ), momentum, 0.01f ) );
	EXPECT_NEAR( momentum.Dot( m_Body.GetAngularVelocity() ), energy, energy * 0.01f );
}

// Note: Thin bodies have very little inertia around one axis, so a small error there is a lot of energy
TEST_F( PhysicsWorldTests, SpinningNeverGainsEnergyHoweverThinOrFast )
{
	const Vec3 halfSizes[]  = { Vec3( 0.5f, 0.01f, 0.01f ), Vec3( 0.5f, 0.05f, 0.01f ), Vec3( 0.5f, 0.5f, 0.01f ), Vec3( 0.35f, 0.12f, 0.02f ), Vec3( 0.3f, 0.2f, 0.1f ) };
	const Vec3 directions[] = { Vec3( 0.02f, 1.0f, 0.0f ), Vec3( 0.02f, 0.01f, 1.0f ), Vec3( 0.3f, 1.0f, 0.2f ) };
	m_World.SetGravity( Vec3::V_Zero );
	for( const Vec3& halfSize : halfSizes )
	{
		SetMassProperties( m_Body, 1.0f, GetBoxMassProperties( halfSize ) );
		for( const Vec3& direction : directions )
		{
			for( const float speed : { 30.0f, 100.0f, 500.0f } )
			{
				SCOPED_TRACE( testing::Message() << "half size " << halfSize.x << " " << halfSize.y << " " << halfSize.z << ", " << speed << " rad/s" );
				m_Body.SetInterpolatedPose( RigidTransform() );
				m_Body.SetAngularVelocity( Normalize( direction ) * Scalar( speed ) );
				const Vec3  momentum = GetAngularMomentum( m_Body );
				const float energy   = momentum.Dot( m_Body.GetAngularVelocity() );
				float       highest  = 0.0f;
				float       lowest   = energy;
				for( int i = 0; i < 600; ++i )
				{
					m_World.Update( kStep );
					const float now = GetAngularMomentum( m_Body ).Dot( m_Body.GetAngularVelocity() );
					highest         = Max( highest, now );
					lowest          = Min( lowest, now );
				}
				EXPECT_LT( highest, energy * 1.01f );
				EXPECT_GT( lowest, energy * 0.9f );
				EXPECT_LT( ( GetAngularMomentum( m_Body ) - momentum ).Length(), momentum.Length() * 0.02f );
			}
		}
	}
}

// Note: A rod has the same inertia around two axes, so the exact motion is known: its long axis goes around the momentum at an even speed
TEST_F( PhysicsWorldTests, ARodWobblesAroundItsMomentumAsItShould )
{
	const Vec3 inertia( 0.01f, 2.0f, 2.0f );
	m_World.SetGravity( Vec3::V_Zero );
	SetMassAndInertia( m_Body, 1.0f, inertia );
	m_Body.SetAngularVelocity( Vec3( 40.0f, 3.0f, 0.0f ) );
	const Vec3 momentum = GetAngularMomentum( m_Body );
	RunFrames( 60, kStep );

	const Quat turned = GetQuatFromRotationVector( momentum / Scalar( inertia.y ) );
	EXPECT_TRUE( IsClose( m_Body.GetPose().rotation.Rotate( Vec3::V_Right ), turned.Rotate( Vec3::V_Right ), 1e-2f ) );
}

TEST_F( PhysicsWorldTests, NothingTurnsItAroundALockedAxis )
{
	m_World.SetGravity( Vec3::V_Zero );
	SetMassAndInertia( m_Body, 2.0f, Vec3( 1.0f, 2.0f, 3.0f ) );
	m_Body.SetInterpolatedPose( RigidTransform( Vec3::V_Zero, GetQuatFromEuler( Vec3( 30.0f, 50.0f, 70.0f ) ) ) );
	const Vec3 momentum( 3.0f, -2.0f, 4.0f );
	const Quat axes = m_Body.GetPose().rotation * m_Body.GetBody().GetInertiaAxes();
	for( u32 locked = 1; locked < 8; ++locked )
	{
		SCOPED_TRACE( locked );
		const bool bLocked[3] = { ( locked & 1 ) != 0, ( locked & 2 ) != 0, ( locked & 4 ) != 0 };
		m_Body.SetLockedRotation( bLocked[0], bLocked[1], bLocked[2] );
		BodyMass mass;
		mass.mass           = m_Body.GetMass();
		mass.inertia        = m_Body.GetBody().GetInertia();
		mass.bLockedX       = bLocked[0];
		mass.bLockedY       = bLocked[1];
		mass.bLockedZ       = bLocked[2];
		const Vec3 turn     = mass.ApplyInverseInertia( axes, momentum );
		const Vec3 reached  = axes.Rotate( axes.Inverse().Rotate( turn ) * m_Body.GetBody().GetInertia() );
		const Vec3 asForced = mass.ApplyInverseInertia( axes, momentum + Vec3( bLocked[0] ? 9.0f : 0.0f, bLocked[1] ? 9.0f : 0.0f, bLocked[2] ? 9.0f : 0.0f ) );
		EXPECT_TRUE( turn == asForced );
		for( u32 axis = 0; axis < 3; ++axis )
		{
			// Note: The turn that it gets has all the momentum around the axes that aren't locked
			if( bLocked[axis] )
			{
				EXPECT_EQ( turn[axis], 0.0f );
			}
			else
			{
				EXPECT_NEAR( reached[axis], momentum[axis], 1e-4f );
			}
		}
	}

	// Note: Tries an impulse away from the center, a torque and a velocity
	const Quat orientation = m_Body.GetPose().rotation;
	m_Body.ApplyImpulseAt( Vec3( 0.0f, 4.0f, 0.0f ), Vec3( 1.0f, 0.0f, 1.0f ) );
	m_Body.AddTorque( momentum );
	m_Body.SetAngularVelocity( momentum );
	RunFrames( 60, kStep );
	EXPECT_TRUE( m_Body.GetPose().rotation == orientation );
	EXPECT_TRUE( IsClose( m_Body.GetLinearVelocity(), Vec3( 0.0f, 2.0f, 0.0f ), 1e-5f ) );
}

TEST_F( PhysicsWorldTests, TumblingWithALockedAxisKeepsTheEnergy )
{
	m_World.SetGravity( Vec3::V_Zero );
	SetMassAndInertia( m_Body, 1.0f, Vec3( 1.0f, 2.0f, 3.0f ) );
	m_Body.SetInterpolatedPose( RigidTransform( Vec3::V_Zero, GetQuatFromEuler( Vec3( 20.0f, 30.0f, 0.0f ) ) ) );
	m_Body.SetLockedRotation( false, false, true );
	m_Body.SetAngularVelocity( Vec3( 1.0f, 3.0f, 5.0f ) );
	const Vec3  momentum = GetAngularMomentum( m_Body );
	const float energy   = momentum.Dot( m_Body.GetAngularVelocity() );

	RunFrames( 600, kStep );
	const Vec3 after = GetAngularMomentum( m_Body );
	EXPECT_EQ( m_Body.GetAngularVelocity().z, 0.0f );
	EXPECT_NEAR( after.x, momentum.x, 0.02f );
	EXPECT_NEAR( after.y, momentum.y, 0.02f );
	EXPECT_NEAR( after.Dot( m_Body.GetAngularVelocity() ), energy, energy * 0.01f );
}

TEST_F( PhysicsWorldTests, AThinBodyWithALockedAxisGainsNoEnergyWhenFast )
{
	m_World.SetGravity( Vec3::V_Zero );
	for( const Vec3& halfSize : { Vec3( 0.5f, 0.01f, 0.01f ), Vec3( 0.3f, 0.2f, 0.1f ) } )
	{
		SCOPED_TRACE( halfSize.y );
		m_Body.SetLockedRotation( false, false, true );
		SetMassProperties( m_Body, 1.0f, GetBoxMassProperties( halfSize ) );
		m_Body.SetInterpolatedPose( RigidTransform() );
		m_Body.SetAngularVelocity( Normalize( Vec3( 0.3f, 1.0f, 0.0f ) ) * Scalar( 100.0f ) );
		const float energy  = GetAngularMomentum( m_Body ).Dot( m_Body.GetAngularVelocity() );
		float       highest = 0.0f;
		for( int i = 0; i < 1200; ++i )
		{
			m_World.Update( kStep );
			highest = Max( highest, GetAngularMomentum( m_Body ).Dot( m_Body.GetAngularVelocity() ) );
		}
		EXPECT_LT( highest, energy * 1.05f );
	}
}

TEST_F( PhysicsWorldTests, LockingAnAxisStopsItsTurnButOnlyOfADynamicBody )
{
	m_World.SetGravity( Vec3::V_Zero );
	m_Body.SetAngularVelocity( Vec3( 1.0f, 2.0f, 3.0f ) );
	m_Body.SetLockedRotation( true, false, true );
	EXPECT_TRUE( m_Body.GetAngularVelocity() == Vec3( 0.0f, 2.0f, 0.0f ) );

	// Note: A Kinematic body turns with the velocity it is given
	m_Body.SetBodyType( BodyType::Kinematic );
	m_Body.SetAngularVelocity( Vec3( 1.0f, 0.0f, 0.0f ) );
	RunFrames( 60, kStep );
	EXPECT_NEAR( fabsf( m_Body.GetPose().rotation.Dot( GetQuatFromRotationVector( Vec3( 1.0f, 0.0f, 0.0f ) ) ) ), 1.0f, 1e-4f );
	m_Body.SetBodyType( BodyType::Dynamic );
	EXPECT_TRUE( m_Body.GetAngularVelocity() == Vec3::V_Zero );

	// Note: Placing the body can turn it
	const Quat turned = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 40.0f ) );
	m_Body.SetInterpolatedPose( RigidTransform( Vec3::V_Zero, turned ) );
	EXPECT_NEAR( fabsf( m_Body.GetInterpolatedPose().rotation.Dot( turned ) ), 1.0f, 1e-6f );
}

TEST_F( PhysicsWorldTests, TurnsAroundACentroidAwayFromIt )
{
	MassProperties properties;
	properties.centroid = Vec3( 2.0f, 0.0f, 0.0f );
	m_World.SetGravity( Vec3::V_Zero );
	SetMassProperties( m_Body, 1.0f, properties );
	m_Body.SetLinearVelocity( Vec3::V_Up );
	m_Body.SetAngularVelocity( Vec3( 0.0f, 0.0f, ToRadians( 180.0f ) ) );
	RunFrames( 60, kStep );

	EXPECT_TRUE( IsClose( m_Body.GetCentroid(), Vec3( 2.0f, 1.0f, 0.0f ), 1e-3f ) );
	EXPECT_TRUE( IsClose( m_Body.GetPose().position, Vec3( 4.0f, 1.0f, 0.0f ), 1e-2f ) );
}

// Note: Gravity pulls from the centroid, so the body falls without turning
TEST_F( PhysicsWorldTests, FallsStraightWithItsCentroidAside )
{
	MassProperties properties;
	properties.centroid = Vec3( 2.0f, 1.0f, 0.0f );
	SetMassProperties( m_Body, 1.0f, properties );
	RunFrames( 60, kStep );

	EXPECT_LT( m_Body.GetPose().position.y, -4.0f );
	EXPECT_NEAR( m_Body.GetPose().position.x, 0.0f, 1e-5f );
	EXPECT_TRUE( m_Body.GetPose().rotation == Quat::V_Identity );
}

TEST_F( PhysicsWorldTests, ANewCentroidKeepsThePlaceAndTheMotion )
{
	const RigidTransform pose( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) );
	const Vec3           point( 5.0f, -1.0f, 2.0f );
	m_Body.SetInterpolatedPose( pose );
	m_Body.SetLinearVelocity( Vec3( 1.0f, 0.0f, -2.0f ) );
	m_Body.SetAngularVelocity( Vec3( 0.5f, 3.0f, 1.0f ) );
	const Vec3 velocity = m_Body.GetVelocityAt( point );

	MassProperties properties;
	properties.centroid = Vec3( 2.0f, 1.0f, -1.0f );
	SetMassProperties( m_Body, 5.0f, properties );
	EXPECT_TRUE( m_Body.GetPose() == pose );
	EXPECT_TRUE( IsClose( m_Body.GetVelocityAt( point ), velocity, 1e-5f ) );
	EXPECT_TRUE( IsClose( m_Body.GetLinearVelocity(), m_Body.GetVelocityAt( m_Body.GetCentroid() ), 1e-5f ) );
	EXPECT_FALSE( IsClose( m_Body.GetLinearVelocity(), Vec3( 1.0f, 0.0f, -2.0f ), 0.1f ) );
}

// Note: The body turns fast, as its position goes around the centroid and not straight between two steps
TEST_F( PhysicsWorldTests, IsDrawnAndPlacedAroundItsCentroid )
{
	const Vec3     centroid( 2.0f, 0.0f, 0.0f );
	MassProperties properties;
	properties.centroid = centroid;
	m_Body.SetBodyType( BodyType::Kinematic );
	SetMassProperties( m_Body, 1.0f, properties );
	m_Body.SetAngularVelocity( Vec3( 0.0f, 0.0f, 20.0f ) );
	m_World.Update( kStep * 1.5f );
	EXPECT_TRUE( IsClose( TransformPoint( m_Body.GetInterpolatedPose(), centroid ), centroid, 1e-5f ) );

	const RigidTransform pose( Vec3( 0.0f, 10.0f, 0.0f ), GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) );
	m_Body.SetInterpolatedPose( pose );
	EXPECT_TRUE( m_Body.GetInterpolatedPose() == pose );
	EXPECT_TRUE( IsClose( m_Body.GetCentroid(), Vec3( 0.0f, 12.0f, 0.0f ), 1e-5f ) );
}

// Note: Compares the same solid in two spaces, one of them turned and moved
TEST_F( PhysicsWorldTests, TumblesTheSameWhateverItsSpaceIs )
{
	const RigidTransform space( Vec3( 1.0f, -2.0f, 0.5f ), GetQuatFromEuler( Vec3( 20.0f, 40.0f, 60.0f ) ) );
	MassProperties       properties;
	properties.inertia = Vec3( 1.0f, 2.0f, 3.0f );
	SetMassProperties( m_Body, 2.0f, properties );

	PhysicsActor&  other           = *m_World.CreateActor();
	MassProperties otherProperties = properties;
	otherProperties.centroid       = space.position;
	otherProperties.axes           = space.rotation;
	SetMassProperties( other, 2.0f, otherProperties );
	other.SetInterpolatedPose( Inverse( space ) );

	for( PhysicsActor* body : { &m_Body, &other } )
	{
		body->SetAngularVelocity( Vec3( 1.0f, 3.0f, 0.5f ) );
		body->ApplyImpulseAt( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( 0.2f, 0.0f, -0.3f ) );
	}
	RunFrames( 60, kStep );

	const RigidTransform expected = m_Body.GetPose() * Inverse( space );
	EXPECT_TRUE( IsClose( other.GetCentroid(), m_Body.GetCentroid(), 1e-3f ) );
	EXPECT_TRUE( IsClose( other.GetPose().position, expected.position, 1e-2f ) );
	EXPECT_NEAR( fabsf( other.GetPose().rotation.Dot( expected.rotation ) ), 1.0f, 1e-4f );
	EXPECT_TRUE( IsClose( other.GetAngularVelocity(), m_Body.GetAngularVelocity(), 1e-2f ) );
}

TEST_F( PhysicsWorldTests, AForceKeepsItsDirectionWhileTheBodySpins )
{
	// Note: One frame of three steps, in which the body turns more than half a turn
	m_World.SetGravity( Vec3::V_Zero );
	m_Body.SetAngularVelocity( Vec3( 0.0f, 70.0f, 0.0f ) );
	m_Body.AddForce( Vec3( 10.0f, 0.0f, 0.0f ) );
	m_World.Update( 3.0f * m_World.GetStepTime() + 1e-4f );
	EXPECT_GT( m_Body.GetLinearVelocity().x, 0.1f );
	EXPECT_NEAR( m_Body.GetLinearVelocity().z, 0.0f, 1e-5f );
}

TEST_F( PhysicsWorldTests, ABodyLeftAloneKeepsItsEnergyForAMinute )
{
	const Vec3 linear( 0.3f, -0.2f, 0.1f );
	m_World.SetGravity( Vec3::V_Zero );
	m_World.SetCanSleep( false );
	SetMassProperties( m_Body, 2.0f, GetBoxMassProperties( Vec3( 0.2f, 0.5f, 0.3f ) ) );
	m_Body.SetLinearVelocity( linear );
	m_Body.SetAngularVelocity( Vec3( 3.0f, 6.0f, -2.0f ) );
	const auto getEnergyFn = [this]() {
		const Vec3 turning = ( m_Body.GetPose().rotation * m_Body.GetBody().GetInertiaAxes() ).Inverse().Rotate( m_Body.GetAngularVelocity() );
		return ( turning * turning ).Dot( m_Body.GetBody().GetInertia() );
	};
	const float energy = getEnergyFn();
	for( int i = 0; i < 3600; ++i )
	{
		m_World.Update( m_World.GetStepTime() );
	}
	EXPECT_NEAR( getEnergyFn() / energy, 1.0f, 0.025f );
	EXPECT_TRUE( IsClose( m_Body.GetLinearVelocity(), linear, 1e-3f ) );
}

TEST_F( PhysicsWorldTests, WithoutTurningItsVelocityStaysExact )
{
	const Vec3 linear( 0.3f, -0.2f, 0.1f );
	m_World.SetGravity( Vec3::V_Zero );
	m_World.SetCanSleep( false );
	m_Body.SetInterpolatedPose( RigidTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ) ) );
	m_Body.SetLinearVelocity( linear );
	const Vec3 start    = m_Body.GetLinearVelocity();
	const Quat rotation = m_Body.GetPose().rotation;
	for( int i = 0; i < 3600; ++i )
	{
		m_World.Update( m_World.GetStepTime() );
	}
	EXPECT_EQ( m_Body.GetLinearVelocity(), start );
	EXPECT_EQ( m_Body.GetPose().rotation, rotation );
}
