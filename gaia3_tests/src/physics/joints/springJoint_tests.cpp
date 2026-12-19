#include "jointTests.h"
#include "testAsserts.h"

#include <physics/joints/springJoint.h>

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/sphereCollider.h>

namespace
{
constexpr float kGravity = 9.81f;
constexpr float kLength  = 2.0f;

class SpringJointTests : public JointTests
{
protected:
	// Note: Hanging from the origin at its resting length
	SpringJoint& AddWeight( float mass = 1.0f )
	{
		const Vec3 place( 0.0f, -kLength, 0.0f );
		m_Weight = &AddObject( new_unique<SphereCollider>( 0.2f ), RigidTransform( place, Quat::V_Identity ), mass );
		m_Spring = new_unique<SpringJoint>( nullptr, m_Weight, Vec3::V_Zero, place );
		m_World.AddJoint( m_Spring.get() );
		return *m_Spring;
	}

	// Note: How far under its resting length it is
	float GetSink() const { return m_Spring->GetDistance() - kLength; }

	RigidBody*          m_Weight = nullptr;
	unique<SpringJoint> m_Spring;
};

// Note: How far a weight sinks a spring of that frequency, whatever the weight is
float GetRestingSink( float frequency )
{
	const float speed = frequency * 2.0f * kPi;
	return kGravity / ( speed * speed );
}
} // namespace

TEST_F( SpringJointTests, AWeightSinksAsFarAsItShould )
{
	for( const float mass : { 0.1f, 1.0f, 500.0f } )
	{
		for( const float frequency : { 1.0f, 3.0f, 10.0f } )
		{
			SCOPED_TRACE( testing::Message() << mass << " " << frequency );
			AddWeight( mass ).SetSpring( frequency, 1.0f );
			RunSeconds( 5.0f );
			EXPECT_NEAR( GetSink(), GetRestingSink( frequency ), 0.001f );
			EXPECT_LT( m_Weight->GetLinearVelocity().Length(), 0.001f );
			RemoveObjects();
		}
	}
}

TEST_F( SpringJointTests, SwingsAtItsFrequency )
{
	// Note: The last swings are slower than what counts as still
	m_World.SetCanSleep( false );
	for( const float frequency : { 0.5f, 1.0f, 2.0f } )
	{
		SCOPED_TRACE( frequency );
		AddWeight().SetSpring( frequency, 0.0f );
		const float middle = GetRestingSink( frequency );
		float       last   = 0.0f;
		int         passes = 0;
		const int   steps  = static_cast<int>( roundf( 10.0f / m_World.GetStepTime() ) );
		for( int i = 0; i < steps; ++i )
		{
			RunSeconds( m_World.GetStepTime() );
			passes += ( GetSink() > middle ) != ( last > middle ) ? 1 : 0;
			last = GetSink();

			// Note: It never gains energy, so it never goes over where it was let go
			EXPECT_GT( GetSink(), -0.001f );
		}
		EXPECT_NEAR( static_cast<float>( passes ), 10.0f * frequency * 2.0f, 1.0f );
		RemoveObjects();
	}
}

TEST_F( SpringJointTests, StopsAsSoonAsItsDampingSays )
{
	constexpr float kFrequency = 1.0f;
	const float     middle     = GetRestingSink( kFrequency );
	for( const float damping : { 0.1f, 0.3f, 0.6f } )
	{
		SCOPED_TRACE( damping );
		AddWeight().SetSpring( kFrequency, damping );

		// Note: How far past the middle its first swing goes, as a share of where it started
		float lowest = 0.0f;
		for( int i = 0; i < 60; ++i )
		{
			RunSeconds( m_World.GetStepTime() );
			lowest = Max( lowest, GetSink() );
		}
		const float expected = expf( -kPi * damping / sqrtf( 1.0f - damping * damping ) );
		EXPECT_NEAR( ( lowest - middle ) / middle, expected, 0.05f );
		RemoveObjects();
	}

	AddWeight().SetSpring( kFrequency, 1.0f );
	for( int i = 0; i < 300; ++i )
	{
		RunSeconds( m_World.GetStepTime() );
		EXPECT_LT( GetSink(), middle + 0.001f );
	}
}

TEST_F( SpringJointTests, AVeryStiffOneIsSteady )
{
	AddWeight().SetSpring( 1000.0f, 0.0f );
	m_Weight->SetLinearVelocity( Vec3( 3.0f, 5.0f, 0.0f ) );
	for( int i = 0; i < 600; ++i )
	{
		RunSeconds( m_World.GetStepTime() );
		EXPECT_NEAR( GetSink(), 0.0f, 0.03f );
		EXPECT_LT( m_Weight->GetLinearVelocity().Length(), 8.0f );
	}
}

TEST_F( SpringJointTests, StopsAtItsShortestAndLongestLengths )
{
	SpringJoint& spring = AddWeight();
	spring.SetSpring( 0.5f, 0.0f );
	spring.SetRange( kLength - 0.1f, kLength + 0.2f );
	m_Weight->SetLinearVelocity( Vec3( 0.0f, 6.0f, 0.0f ) );
	float lowest  = 0.0f;
	float highest = 0.0f;
	for( int i = 0; i < 300; ++i )
	{
		RunSeconds( m_World.GetStepTime() );
		lowest  = Min( lowest, GetSink() );
		highest = Max( highest, GetSink() );
	}
	EXPECT_NEAR( lowest, -0.1f, 0.002f );
	EXPECT_NEAR( highest, 0.2f, 0.002f );
	EXPECT_NEAR( GetSink(), 0.2f, 0.002f );
}

TEST_F( SpringJointTests, WithoutAFrequencyItIsARope )
{
	SpringJoint& rope = AddWeight();
	rope.SetSpring( 0.0f, 0.0f );
	rope.SetRange( 0.0f, kLength );
	RunSeconds( 1.0f );
	EXPECT_NEAR( GetSink(), 0.0f, 0.001f );

	// Note: It doesn't push, so it falls freely when thrown up
	m_Weight->SetLinearVelocity( Vec3( 0.0f, 4.0f, 0.0f ) );
	RunSeconds( 0.5f );
	EXPECT_NEAR( m_Weight->GetLinearVelocity().y, 4.0f - kGravity * 0.5f, 0.01f );
}

TEST_F( SpringJointTests, TwoBodiesPullEachOtherAndKeepTheirMomentum )
{
	m_World.SetGravity( Vec3::V_Zero );
	const Vec3  halfSize( 0.2f, 0.2f, 0.2f );
	RigidBody&  light = AddObject( new_unique<BoxCollider>( halfSize ), RigidTransform( Vec3( -1.0f, 0.0f, 0.0f ), Quat::V_Identity ), 1.0f );
	RigidBody&  heavy = AddObject( new_unique<BoxCollider>( halfSize ), RigidTransform( Vec3( 1.0f, 0.0f, 0.0f ), Quat::V_Identity ), 3.0f );
	SpringJoint spring( &light, &heavy, light.GetCentroid(), heavy.GetCentroid() );
	spring.SetLength( 1.0f );
	spring.SetSpring( 1.0f, 0.3f );
	m_World.AddJoint( &spring );
	RunSeconds( 10.0f );
	EXPECT_NEAR( spring.GetDistance(), 1.0f, 0.005f );
	EXPECT_TRUE( IsClose( light.GetLinearVelocity() + heavy.GetLinearVelocity() * Scalar( 3.0f ), Vec3::V_Zero, 0.001f ) );
	EXPECT_TRUE( IsClose( light.GetCentroid() + heavy.GetCentroid() * Scalar( 3.0f ), Vec3( 2.0f, 0.0f, 0.0f ), 0.005f ) );
	m_World.RemoveJoint( &spring );
}

TEST_F( SpringJointTests, APlatformRestsLevelOnFourOfThem )
{
	constexpr float kFrequency = 3.0f;

	RigidBody&                       platform = AddObject( new_unique<BoxCollider>( Vec3( 1.0f, 0.1f, 0.6f ) ), RigidTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat::V_Identity ), 100.0f );
	std::vector<unique<SpringJoint>> springs;
	for( const float x : { -0.8f, 0.8f } )
	{
		for( const float z : { -0.5f, 0.5f } )
		{
			SpringJoint& spring = *springs.emplace_back( new_unique<SpringJoint>( nullptr, &platform, Vec3( x, 0.0f, z ), Vec3( x, 0.9f, z ) ) );
			spring.SetSpring( kFrequency, 0.5f );
			m_World.AddJoint( &spring );
		}
	}

	// Note: They only push, so without anything that holds it sideways it has to start without leaning
	RunSeconds( 2.0f );
	EXPECT_TRUE( IsClose( platform.GetPose().rotation.Rotate( Vec3::V_Up ), Vec3::V_Up, 0.01f ) );
	EXPECT_GT( platform.GetCentroid().y, 0.9f );
	EXPECT_LT( platform.GetCentroid().y, 1.0f );
	for( const unique<SpringJoint>& spring : springs )
	{
		m_World.RemoveJoint( spring.get() );
	}
}
