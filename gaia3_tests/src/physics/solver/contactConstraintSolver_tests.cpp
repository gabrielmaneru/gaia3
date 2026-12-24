#include "../testActors.h"
#include "testAsserts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <math.h>
#include <set>
#include <utility>
#include <vector>

namespace
{
constexpr float kStep = 1.0f / PhysicsWorld::kDefaultStepRate;

unique<Collider> MakeBox( const Vec3& size )
{
	return new_unique<BoxCollider>( size * Scalar( 0.5f ) );
}

unique<Collider> MakeSphere( float radius )
{
	return new_unique<SphereCollider>( radius );
}

// Note: A dome with a few corners, over a flat base
shared<CollisionHull> MakeDome()
{
	constexpr int     kSides = 8;
	std::vector<Vec3> points = { Vec3( 0.0f, 0.6f, 0.0f ) };
	for( int i = 0; i < kSides; ++i )
	{
		const Vec3 around = GetQuatFromEuler( Vec3( 0.0f, 360.0f / kSides * static_cast<float>( i ), 0.0f ) ).Rotate( Vec3( 0.5f, 0.0f, 0.0f ) );
		points.push_back( around );
		points.push_back( around * Scalar( 0.8f ) + Vec3( 0.0f, 0.4f, 0.0f ) );
	}
	return new_shared<CollisionHull>( ConvexHull( points ) );
}

// Note: A flat mesh with many triangles, with its top at 0
unique<Collider> MakeMeshFloor()
{
	std::vector<Vec3> positions;
	std::vector<u32>  indices;
	for( int x = -10; x < 10; ++x )
	{
		for( int z = -10; z < 10; ++z )
		{
			const u32   first = static_cast<u32>( positions.size() );
			const float left  = static_cast<float>( x );
			const float back  = static_cast<float>( z );
			positions.insert( positions.end(), { Vec3( left, 0.0f, back ), Vec3( left, 0.0f, back + 1.0f ), Vec3( left + 1.0f, 0.0f, back + 1.0f ), Vec3( left + 1.0f, 0.0f, back ) } );
			indices.insert( indices.end(), { first, first + 1, first + 2, first, first + 2, first + 3 } );
		}
	}

	return new_unique<MeshCollider>( new_shared<CollisionMesh>( positions, indices ) );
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

class ContactConstraintSolverTests : public testing::Test
{
protected:
	PhysicsActor& AddObject( unique<Collider> collider, const Vec3& position, const Vec3& euler = Vec3::V_Zero, BodyType type = BodyType::Dynamic )
	{
		m_Objects.push_back( &AddActor( m_World, std::move( collider ), RigidTransform( position, GetQuatFromEuler( euler ) ), type ) );
		return *m_Objects.back();
	}

	PhysicsActor& AddStatic( unique<Collider> collider, const Vec3& position, const Vec3& euler = Vec3::V_Zero ) { return AddObject( std::move( collider ), position, euler, BodyType::Static ); }

	// Note: The top of the floor is at 0
	PhysicsActor& AddFloor() { return AddStatic( MakeBox( Vec3( 50.0f, 1.0f, 50.0f ) ), Vec3( 0.0f, -0.5f, 0.0f ) ); }

	void RemoveObjects()
	{
		DestroyActors( m_World );
		m_Objects.clear();
	}

	void RunSteps( int count )
	{
		for( int i = 0; i < count; ++i )
		{
			m_World.Update( m_World.GetStepTime() );
		}
	}

	void RunSeconds( float seconds ) { RunSteps( static_cast<int>( roundf( seconds / m_World.GetStepTime() ) ) ); }

	void SetRollingFriction( float friction )
	{
		for( PhysicsActor* object : m_Objects )
		{
			object->SetRollingFriction( friction );
		}
	}

	float GetDeepest() const
	{
		float deepest = 0.0f;
		for( const Contact& contact : m_World.GetContacts() )
		{
			deepest = Max( deepest, contact.manifold.GetDepth() );
		}
		return deepest;
	}

	PhysicsWorld               m_World;
	std::vector<PhysicsActor*> m_Objects;
};
} // namespace

TEST_F( ContactConstraintSolverTests, ARestingBoxStaysPut )
{
	AddFloor();
	PhysicsActor& box = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ), Vec3( 0.0f, 30.0f, 0.0f ) );
	RunSeconds( 1.0f );
	const Vec3 rested = box.GetCentroid();
	EXPECT_NEAR( rested.y, 0.5f, 0.001f );

	RunSeconds( 10.0f );
	EXPECT_TRUE( IsClose( box.GetCentroid(), rested, 1e-3f ) );
	EXPECT_NEAR( rested.x, 0.0f, 1e-3f );
	EXPECT_NEAR( rested.z, 0.0f, 1e-3f );
	EXPECT_LT( box.GetLinearVelocity().Length(), 1e-3f );
	EXPECT_LT( box.GetAngularVelocity().Length(), 1e-3f );
}

TEST_F( ContactConstraintSolverTests, EveryShapeRestsOnABoxAndOnAMesh )
{
	for( const bool bMesh : { false, true } )
	{
		PhysicsWorld world;
		AddActor( world, bMesh ? MakeMeshFloor() : MakeBox( Vec3( 20.0f, 0.0f, 20.0f ) ), RigidTransform(), BodyType::Static );

		const float heights[] = { 0.5f, 0.5f, 0.4f, 0.6f, 0.4f };
		const Vec3  eulers[]  = { Vec3::V_Zero, Vec3::V_Zero, Vec3( 0.0f, 0.0f, 90.0f ), Vec3::V_Zero, Vec3( 0.0f, 0.0f, 90.0f ) };

		std::vector<unique<Collider>> colliders;
		colliders.push_back( MakeSphere( 0.5f ) );
		colliders.push_back( MakeBox( Vec3::V_One ) );
		colliders.push_back( new_unique<CapsuleCollider>( 0.4f, 0.5f ) );
		colliders.push_back( new_unique<CylinderCollider>( 0.4f, 0.6f ) );
		colliders.push_back( new_unique<CylinderCollider>( 0.4f, 0.6f ) );
		std::vector<PhysicsActor*> bodies;
		for( int i = 0; i < 5; ++i )
		{
			const RigidTransform place( Vec3( i * 3.0f - 6.0f, 1.0f, 0.3f ), GetQuatFromEuler( eulers[i] ) );
			bodies.push_back( &AddActor( world, std::move( colliders[i] ), place ) );
		}
		for( int i = 0; i < 300; ++i )
		{
			world.Update( kStep );
		}
		for( int i = 0; i < 5; ++i )
		{
			// Note: They can slide a bit when they land
			EXPECT_NEAR( bodies[i]->GetCentroid().y, heights[i], 0.001f ) << i;
			EXPECT_TRUE( IsClose( bodies[i]->GetCentroid(), Vec3( i * 3.0f - 6.0f, heights[i], 0.3f ), 0.02f ) ) << i;
			EXPECT_LT( bodies[i]->GetLinearVelocity().Length(), 0.01f ) << i;
		}
	}
}

TEST_F( ContactConstraintSolverTests, ABounceKeepsItsRestitution )
{
	AddFloor();
	constexpr float kDrop = 2.0f;
	for( const float restitution : { 0.0f, 0.5f, 0.8f, 1.0f } )
	{
		PhysicsActor& ball = AddObject( MakeSphere( 0.5f ), Vec3( restitution * 10.0f, 0.5f + kDrop, 0.0f ) );
		ball.SetRestitution( restitution );

		float highest = 0.0f;
		bool  bHit    = false;
		for( int i = 0; i < 180; ++i )
		{
			RunSteps( 1 );
			const float height = ball.GetCentroid().y - 0.5f;
			const float up     = ball.GetLinearVelocity().y;

			// Note: Stops at the top of the first bounce
			if( bHit && up < 0.0f )
				break;

			bHit    = bHit || ( height < 0.5f && up >= 0.0f );
			highest = bHit ? Max( highest, height ) : 0.0f;
		}
		EXPECT_TRUE( bHit ) << restitution;
		EXPECT_NEAR( highest, kDrop * restitution * restitution, 0.15f ) << restitution;
	}
}

// Note: Friction can hold half of the weight, which is enough for a box on a slope of up to 26.6 degrees
TEST_F( ContactConstraintSolverTests, FrictionHoldsABoxOnASlopeUntilItIsTooSteep )
{
	constexpr float kFriction = 0.5f;
	for( const float degrees : { 10.0f, 20.0f, 25.0f, 30.0f, 40.0f } )
	{
		m_World.SetGravity( Vec3::V_Zero );
		const Vec3 along = GetQuatFromEuler( Vec3( 0.0f, 0.0f, degrees ) ).Rotate( Vec3::V_Left );
		const Vec3 up    = GetQuatFromEuler( Vec3( 0.0f, 0.0f, degrees ) ).Rotate( Vec3::V_Up );
		const Vec3 place( 0.0f, 0.0f, degrees * 10.0f );
		AddStatic( MakeBox( Vec3( 80.0f, 1.0f, 5.0f ) ), place - up * Scalar( 0.5f ), Vec3( 0.0f, 0.0f, degrees ) );
		PhysicsActor& box = AddObject( MakeBox( Vec3( 1.0f, 0.5f, 1.0f ) ), place + up * Scalar( 0.249f ), Vec3( 0.0f, 0.0f, degrees ) );

		m_World.SetGravity( Vec3( 0.0f, -10.0f, 0.0f ) );
		RunSeconds( 2.0f );
		const float angle    = ToRadians( degrees );
		const float expected = Max( 10.0f * ( sinf( angle ) - kFriction * cosf( angle ) ), 0.0f );
		EXPECT_NEAR( box.GetLinearVelocity().Dot( along ), expected * 2.0f, 0.05f + expected * 0.05f ) << degrees;
		EXPECT_NEAR( ( box.GetCentroid() - place ).Dot( along ), expected * 2.0f, 0.02f + expected * 0.1f ) << degrees;
	}
}

TEST_F( ContactConstraintSolverTests, ALockedCapsuleLandsAndIsHitWithoutTurning )
{
	AddFloor();
	const Vec3    euler( 30.0f, 0.0f, 0.0f );
	PhysicsActor& capsule = AddObject( new_unique<CapsuleCollider>( 0.3f, 0.6f ), Vec3( 0.0f, 2.0f, 0.0f ), euler );
	capsule.SetLockedRotation( true, true, true );
	const Quat orientation = capsule.GetPose().rotation;
	RunSeconds( 2.0f );
	EXPECT_TRUE( capsule.GetPose().rotation == orientation );
	EXPECT_NEAR( capsule.GetCentroid().y, 0.3f + 0.6f * cosf( ToRadians( 30.0f ) ), 0.01f );
	EXPECT_LT( capsule.GetLinearVelocity().Length(), 1e-3f );

	const float before = capsule.GetCentroid().x;
	AddObject( MakeSphere( 0.3f ), capsule.GetCentroid() + Vec3( -2.0f, 0.4f, 0.1f ) ).SetLinearVelocity( Vec3( 10.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_TRUE( capsule.GetPose().rotation == orientation );
	EXPECT_GT( capsule.GetCentroid().x, before + 0.1f );
}

TEST_F( ContactConstraintSolverTests, AHitOnlyTurnsItAroundItsFreeAxis )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& box = AddObject( MakeBox( Vec3::V_One ), Vec3::V_Zero );
	box.SetLockedRotation( true, false, true );
	AddObject( MakeSphere( 0.2f ), Vec3( -2.0f, 0.3f, 0.3f ) ).SetLinearVelocity( Vec3( 8.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_GT( fabsf( box.GetAngularVelocity().y ), 0.5f );
	EXPECT_EQ( box.GetAngularVelocity().x, 0.0f );
	EXPECT_EQ( box.GetAngularVelocity().z, 0.0f );
	EXPECT_TRUE( IsClose( box.GetPose().rotation.Rotate( Vec3::V_Up ), Vec3::V_Up, 1e-5f ) );
}

TEST_F( ContactConstraintSolverTests, AHitOffTheCenterOfALockedBoxMovesItAsMuch )
{
	m_World.SetGravity( Vec3::V_Zero );
	float speeds[3];
	for( u32 i = 0; i < 3; ++i )
	{
		// Note: Hit at its center, away from it, and away from it without locked axes
		const Vec3    place( 0.0f, static_cast<float>( i ) * 10.0f, 0.0f );
		PhysicsActor& box = AddObject( MakeBox( Vec3::V_One ), place );
		box.SetLockedRotation( i < 2, i < 2, i < 2 );
		AddObject( MakeSphere( 0.2f ), place + Vec3( -2.0f, i == 0 ? 0.0f : 0.4f, 0.0f ) ).SetLinearVelocity( Vec3( 8.0f, 0.0f, 0.0f ) );
		RunSeconds( 1.0f );
		speeds[i] = box.GetLinearVelocity().x;
	}
	EXPECT_NEAR( speeds[0], 4.0f, 0.01f );
	EXPECT_NEAR( speeds[1], speeds[0], 0.01f );
	EXPECT_LT( speeds[2], speeds[0] - 0.5f );
}

TEST_F( ContactConstraintSolverTests, LockedBoxesStillSlideRestAndStack )
{
	// Note: The distance depends on the angle and the friction
	constexpr float kDegrees = 30.0f;
	const Quat      slope    = GetQuatFromEuler( Vec3( 0.0f, 0.0f, kDegrees ) );
	const Vec3      up       = slope.Rotate( Vec3::V_Up );
	const Vec3      place( 0.0f, 0.0f, 100.0f );
	AddStatic( MakeBox( Vec3( 80.0f, 1.0f, 5.0f ) ), place - up * Scalar( 0.5f ), Vec3( 0.0f, 0.0f, kDegrees ) );
	PhysicsActor& sliding = AddObject( MakeBox( Vec3( 1.0f, 0.5f, 1.0f ) ), place + up * Scalar( 0.249f ), Vec3( 0.0f, 0.0f, kDegrees ) );
	sliding.SetLockedRotation( true, true, true );

	AddFloor();
	std::vector<PhysicsActor*> stack;
	for( u32 i = 0; i < 8; ++i )
	{
		stack.push_back( &AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ) ) );
		stack.back()->SetLockedRotation( true, i % 2 == 0, true );
	}

	m_World.SetGravity( Vec3( 0.0f, -10.0f, 0.0f ) );
	RunSeconds( 2.0f );
	constexpr float kFriction = 0.5f;
	const float     angle     = ToRadians( kDegrees );
	const float     expected  = 2.0f * 10.0f * ( sinf( angle ) - kFriction * cosf( angle ) );
	EXPECT_NEAR( sliding.GetLinearVelocity().Dot( slope.Rotate( Vec3::V_Left ) ), expected, 0.05f + expected * 0.05f );

	RunSeconds( 5.0f );
	for( u32 i = 0; i < stack.size(); ++i )
	{
		EXPECT_TRUE( IsClose( stack[i]->GetCentroid(), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ), 0.02f ) ) << i;
		EXPECT_LT( stack[i]->GetLinearVelocity().Length(), 1e-2f );
	}
}

TEST_F( ContactConstraintSolverTests, AStackOfBoxesStaysStanding )
{
	AddFloor();
	constexpr int kCount = 10;
	for( int i = 0; i < kCount; ++i )
	{
		AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ) );
	}
	RunSeconds( 20.0f );
	for( int i = 0; i < kCount; ++i )
	{
		const PhysicsActor& body = *m_Objects[i + 1];
		EXPECT_TRUE( IsClose( body.GetCentroid(), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ), 0.01f ) ) << i;
		EXPECT_GT( body.GetPose().rotation.Rotate( Vec3::V_Up ).y, 0.999f ) << i;
		EXPECT_LT( body.GetLinearVelocity().Length(), 0.01f ) << i;
	}
}

TEST_F( ContactConstraintSolverTests, AStackFarFromTheOriginStaysStanding )
{
	const Vec3 far( 8192.0f, 0.0f, -8192.0f );
	AddStatic( MakeBox( Vec3( 50.0f, 1.0f, 50.0f ) ), far + Vec3( 0.0f, -0.5f, 0.0f ) );
	for( int i = 0; i < 8; ++i )
	{
		AddObject( MakeBox( Vec3::V_One ), far + Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ) );
	}
	RunSeconds( 5.0f );
	EXPECT_LT( GetDeepest(), 0.002f );
	EXPECT_TRUE( IsClose( m_Objects.back()->GetCentroid(), far + Vec3( 0.0f, 7.5f, 0.0f ), 0.01f ) );
	EXPECT_TRUE( m_Objects.back()->IsAsleep() );
}

// Note: The slope can face any direction, and the friction that holds the box is the same in the space of the slope
TEST_F( ContactConstraintSolverTests, FrictionIsInTheSpaceOfTheFirstBody )
{
	constexpr float kDegrees = 20.0f;
	const Quat      tilt     = GetQuatFromEuler( Vec3( 0.0f, 0.0f, kDegrees ) );
	for( const float heading : { 0.0f, 90.0f, 200.0f } )
	{
		RemoveObjects();
		const RigidTransform slopePose( Vec3::V_Zero, GetQuatFromEuler( Vec3( 0.0f, heading, 0.0f ) ) * tilt );
		PhysicsActor&        slope = AddActor( m_World, MakeBox( Vec3( 10.0f, 1.0f, 10.0f ) ), slopePose, BodyType::Static );
		PhysicsActor&        box   = AddActor( m_World, MakeBox( Vec3::V_One ), RigidTransform( slopePose.rotation.Rotate( Vec3( 0.0f, 1.0f, 0.0f ) ), slopePose.rotation ) );
		slope.SetFriction( 1.0f );
		box.SetFriction( 1.0f );
		RunSeconds( 2.0f );

		ASSERT_EQ( m_World.GetContacts().size(), 1u );
		const Contact& contact = m_World.GetContacts()[0];
		ASSERT_EQ( contact.first, &slope.GetBody() );
		Vec3 friction = Vec3::V_Zero;
		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			friction += contact.impulses[i].friction;
		}

		// Note: The impulse goes up along the slope, and is equal to the part of the weight that pulls down
		const float weight = -m_World.GetGravity().y * kStep / static_cast<float>( m_World.GetSolverSettings().substeps );
		EXPECT_TRUE( IsClose( friction, Vec3( weight * sinf( ToRadians( kDegrees ) ), 0.0f, 0.0f ), weight * 0.01f ) ) << heading;
	}
}

TEST_F( ContactConstraintSolverTests, WarmStartingHoldsAStack )
{
	float deepest[2];
	for( const bool bWarmStart : { false, true } )
	{
		RemoveObjects();

		m_World.SetSolverSettings( SolverSettings{ .bWarmStart = bWarmStart } );
		AddFloor();
		for( int i = 0; i < 8; ++i )
		{
			AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ) );
		}
		RunSeconds( 5.0f );
		deepest[bWarmStart] = GetDeepest();
	}
	EXPECT_LT( deepest[true], 0.002f );
	EXPECT_LT( deepest[true], deepest[false] * 0.5f );
}

// Note: One edge rests on another one and they balance for a while. The contact has to keep its feature and its impulse
TEST_F( ContactConstraintSolverTests, EdgesThatCrossKeepTheirContactBetweenSteps )
{
	const float top = sqrtf( 0.5f );
	AddStatic( MakeBox( Vec3::V_One ), Vec3( 0.0f, -top, 0.0f ), Vec3( 0.0f, 0.0f, 45.0f ) );
	PhysicsActor& box = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, top - 0.004f, 0.0f ), Vec3( 45.0f, 0.0f, 0.0f ) );

	RunSteps( 1 );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	const ContactFeature feature = m_World.GetContacts()[0].manifold.points[0].feature;
	for( int i = 0; i < 30; ++i )
	{
		RunSteps( 1 );
		ASSERT_EQ( m_World.GetContacts().size(), 1u ) << i;
		const Contact& contact = m_World.GetContacts()[0];
		ASSERT_EQ( contact.manifold.pointCount, 1u ) << i;
		EXPECT_EQ( contact.manifold.points[0].feature, feature ) << i;

		// Note: In every substep, the impulse is the weight of the box
		EXPECT_NEAR( contact.impulses[0].normal, -m_World.GetGravity().y * kStep / static_cast<float>( m_World.GetSolverSettings().substeps ), 0.002f ) << i;
	}
	EXPECT_NEAR( box.GetCentroid().y, top, 0.002f );
}

TEST_F( ContactConstraintSolverTests, AHitKeepsTheMomentum )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& first  = AddObject( MakeBox( Vec3( 1.0f, 2.0f, 0.5f ) ), Vec3( -2.0f, 0.3f, 0.1f ), Vec3( 10.0f, 20.0f, 30.0f ) );
	PhysicsActor& second = AddObject( MakeBox( Vec3::V_One ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 40.0f, 10.0f, 0.0f ) );
	second.SetMass( 3.0f );
	first.SetLinearVelocity( Vec3( 4.0f, 0.0f, 0.0f ) );
	second.SetLinearVelocity( Vec3( -1.0f, 0.0f, 0.0f ) );
	second.SetAngularVelocity( Vec3( 0.0f, 1.0f, 0.0f ) );

	const Vec3 momentum        = GetMomentum( first ) + GetMomentum( second );
	const Vec3 angularMomentum = GetAngularMomentum( first ) + GetAngularMomentum( second );
	RunSeconds( 3.0f );
	EXPECT_GT( ( first.GetLinearVelocity() - Vec3( 4.0f, 0.0f, 0.0f ) ).Length(), 1.0f );
	EXPECT_TRUE( IsClose( GetMomentum( first ) + GetMomentum( second ), momentum, 1e-3f ) );
	EXPECT_TRUE( IsClose( GetAngularMomentum( first ) + GetAngularMomentum( second ), angularMomentum, 0.15f ) );
}

TEST_F( ContactConstraintSolverTests, EqualBallsSwapTheirSpeeds )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& first  = AddObject( MakeSphere( 0.5f ), Vec3( -2.0f, 0.0f, 0.0f ) );
	PhysicsActor& second = AddObject( MakeSphere( 0.5f ), Vec3::V_Zero );
	first.SetRestitution( 1.0f );
	first.SetLinearVelocity( Vec3( 3.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_TRUE( IsClose( first.GetLinearVelocity(), Vec3::V_Zero, 1e-3f ) );
	EXPECT_TRUE( IsClose( second.GetLinearVelocity(), Vec3( 3.0f, 0.0f, 0.0f ), 1e-3f ) );
}

TEST_F( ContactConstraintSolverTests, AKinematicBodyPushesWithoutSlowing )
{
	AddFloor();
	PhysicsActor& pusher = AddObject( MakeBox( Vec3::V_One ), Vec3( -2.0f, 0.6f, 0.0f ), Vec3::V_Zero, BodyType::Kinematic );
	PhysicsActor& box    = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ) );
	pusher.SetLinearVelocity( Vec3( 2.0f, 0.0f, 0.0f ) );
	RunSeconds( 3.0f );
	EXPECT_TRUE( IsClose( pusher.GetCentroid(), Vec3( 4.0f, 0.6f, 0.0f ), 1e-3f ) );
	EXPECT_NEAR( box.GetCentroid().x, 5.0f, 0.05f );
	EXPECT_NEAR( box.GetLinearVelocity().x, 2.0f, 0.05f );
}

TEST_F( ContactConstraintSolverTests, AMovingPlatformCarriesWhatIsOnIt )
{
	PhysicsActor& platform = AddObject( MakeBox( Vec3( 4.0f, 1.0f, 4.0f ) ), Vec3( 0.0f, -0.5f, 0.0f ), Vec3::V_Zero, BodyType::Kinematic );
	PhysicsActor& box      = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ) );
	platform.SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.0f ) );
	RunSeconds( 4.0f );
	EXPECT_NEAR( box.GetLinearVelocity().x, 1.0f, 1e-3f );
	EXPECT_NEAR( box.GetCentroid().x, 4.0f, 0.15f );
}

TEST_F( ContactConstraintSolverTests, AStaticBodyPushesNothingWithItsVelocity )
{
	PhysicsActor& floor = AddFloor();
	floor.SetLinearVelocity( Vec3( 5.0f, 5.0f, 0.0f ) );
	PhysicsActor& box = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ) );
	RunSeconds( 1.0f );
	EXPECT_TRUE( IsClose( box.GetCentroid(), Vec3( 0.0f, 0.5f, 0.0f ), 0.01f ) );
}

// Note: The contact is found one step before the box arrives, at any speed. Before, the box went into the floor by what it fell in a step, up
// to 16 cm here
TEST_F( ContactConstraintSolverTests, ADroppedBoxLandsWithoutSinkingIn )
{
	for( const bool bMesh : { false, true } )
	{
		SCOPED_TRACE( bMesh );
		AddStatic( bMesh ? MakeMeshFloor() : MakeBox( Vec3( 50.0f, 1.0f, 50.0f ) ), bMesh ? Vec3::V_Zero : Vec3( 0.0f, -0.5f, 0.0f ) );
		constexpr int kCount = 8;
		for( int i = 0; i < kCount; ++i )
		{
			const float height = 0.2f + static_cast<float>( i ) * 0.7f;
			AddObject( MakeBox( Vec3::V_One ), Vec3( static_cast<float>( i ) * 2.0f - 7.0f, 0.5f + height, 0.0f ), Vec3( 0.0f, static_cast<float>( i ) * 25.0f, 0.0f ) );
		}
		float deepest = 0.0f;
		for( int step = 0; step < 150; ++step )
		{
			RunSteps( 1 );
			deepest = Max( deepest, GetDeepest() );
		}
		EXPECT_LT( deepest, bMesh ? 0.003f : 0.001f );
		for( int i = 0; i < kCount; ++i )
		{
			EXPECT_NEAR( m_Objects[i + 1]->GetCentroid().y, 0.5f, 0.001f ) << i;
		}
		RemoveObjects();
	}
}

TEST_F( ContactConstraintSolverTests, ADeepOverlapComesApartWithoutThrowing )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& first  = AddObject( MakeBox( Vec3::V_One ), Vec3::V_Zero );
	PhysicsActor& second = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.1f, 0.6f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_LT( GetDeepest(), 0.001f );
	EXPECT_NEAR( second.GetCentroid().y - first.GetCentroid().y, 1.0f, 0.03f );
	EXPECT_TRUE( IsClose( first.GetLinearVelocity(), Vec3::V_Zero, 0.01f ) );
	EXPECT_TRUE( IsClose( second.GetLinearVelocity(), Vec3::V_Zero, 0.01f ) );
}

TEST_F( ContactConstraintSolverTests, NothingTripsOnTheEdgesInsideAFloor )
{
	AddStatic( MakeMeshFloor(), Vec3::V_Zero );
	PhysicsActor& ball = AddObject( MakeSphere( 0.5f ), Vec3( -8.0f, 0.499f, 0.21f ) );
	PhysicsActor& box  = AddObject( MakeBox( Vec3::V_One ), Vec3( -8.0f, 0.499f, 4.21f ), Vec3( 0.0f, 20.0f, 0.0f ) );
	for( PhysicsActor* object : { &ball, &box } )
	{
		object->SetFriction( 0.0f );
		object->SetLinearVelocity( Vec3( 5.0f, 0.0f, 0.3f ) );
	}
	for( int i = 0; i < 180; ++i )
	{
		RunSteps( 1 );
		for( const PhysicsActor* object : { &ball, &box } )
		{
			ASSERT_NEAR( object->GetCentroid().y, 0.5f, 0.002f ) << i;
			ASSERT_TRUE( IsClose( object->GetLinearVelocity(), Vec3( 5.0f, 0.0f, 0.3f ), 0.01f ) ) << i;
		}
	}
}

// Note: A ball that starts sliding ends up rolling at five sevenths of its speed
TEST_F( ContactConstraintSolverTests, FrictionTurnsASlidingBallIntoARollingOne )
{
	AddFloor();
	PhysicsActor& ball = AddObject( MakeSphere( 0.5f ), Vec3( 0.0f, 0.5f, 0.0f ) );
	SetRollingFriction( 0.0f );
	ball.SetLinearVelocity( Vec3( 7.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_NEAR( ball.GetLinearVelocity().x, 5.0f, 0.05f );
	EXPECT_NEAR( ball.GetAngularVelocity().z, -10.0f, 0.1f );
}

TEST_F( ContactConstraintSolverTests, ACylinderStaysLyingAndRollsStraight )
{
	constexpr float kSpeed = 2.0f;

	AddFloor();
	for( int i = 0; i < 12; ++i )
	{
		const Vec3    euler( 90.0f, static_cast<float>( i ) * 15.0f, 0.0f );
		const Vec3    place( static_cast<float>( i % 4 ) * 5.0f - 7.5f, 0.5f, static_cast<float>( i / 4 ) * 5.0f - 5.0f );
		PhysicsActor& still = AddObject( new_unique<CylinderCollider>( 0.5f, 0.6f ), place, euler );
		RunSeconds( 5.0f );
		EXPECT_TRUE( IsClose( still.GetCentroid(), place, 0.002f ) ) << i;
	}

	// Note: The balls are apart from each other
	for( int i = 0; i < 6; ++i )
	{
		SCOPED_TRACE( i );
		const float   angle   = static_cast<float>( i ) * 10.0f;
		PhysicsActor& rolling = AddObject( new_unique<CylinderCollider>( 0.5f, 0.6f ), Vec3( 15.0f, 0.5f, 0.0f ), Vec3( 90.0f, angle, 0.0f ) );
		const Vec3    axis    = rolling.GetPose().rotation.Rotate( Vec3::V_Up );
		SetRollingFriction( 0.0f );
		const Vec3 forward = Cross( axis, Vec3::V_Up ) * Scalar( Cross( axis, Vec3::V_Up ).x > 0.0f ? 1.0f : -1.0f );
		rolling.SetLinearVelocity( forward * Scalar( kSpeed ) );
		rolling.SetAngularVelocity( Cross( Vec3::V_Up, forward ) * Scalar( kSpeed / 0.5f ) );
		RunSeconds( 4.0f );
		const Vec3 moved = rolling.GetCentroid() - Vec3( 15.0f, 0.5f, 0.0f );
		EXPECT_NEAR( moved.Dot( forward ), kSpeed * 4.0f, 0.1f );
		EXPECT_NEAR( moved.Dot( axis ), 0.0f, 0.03f );
		rolling.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, 5.0f + static_cast<float>( i ) * 3.0f, 20.0f ), Quat::V_Identity ) );
	}
}

// Note: All the energy of the ball is used by the rolling friction, whose torque is its lever multiplied by the weight
TEST_F( ContactConstraintSolverTests, ARollingBallStopsWhereItsRollingFrictionSays )
{
	constexpr float kSpeed  = 2.0f;
	constexpr float kRadius = 0.5f;

	AddFloor();
	AddStatic( MakeMeshFloor(), Vec3( 0.0f, 0.0f, 100.0f ) );
	for( const float aside : { 0.0f, 100.0f } )
	{
		for( const float friction : { 0.02f, 0.05f } )
		{
			SCOPED_TRACE( testing::Message() << aside << " " << friction );
			PhysicsActor& ball = AddObject( MakeSphere( kRadius ), Vec3( -5.0f, kRadius, aside + friction * 60.0f ) );
			ball.SetRollingFriction( friction );
			ball.SetLinearVelocity( Vec3( kSpeed, 0.0f, 0.0f ) );
			ball.SetAngularVelocity( Vec3( 0.0f, 0.0f, -kSpeed / kRadius ) );
			RunSeconds( 10.0f );
			const float distance = 0.7f * kSpeed * kSpeed * kRadius / ( friction * 9.81f );
			EXPECT_NEAR( ball.GetCentroid().x, distance - 5.0f, distance * 0.02f );
			EXPECT_LT( ball.GetLinearVelocity().Length(), 1e-3f );
			EXPECT_LT( ball.GetAngularVelocity().Length(), 1e-3f );
		}
	}
}

TEST_F( ContactConstraintSolverTests, ABallSpinningInPlaceStops )
{
	constexpr float kSpin   = 5.0f;
	constexpr float kRadius = 0.5f;

	AddFloor().SetRollingFriction( 0.0f );
	PhysicsActor& stops = AddObject( MakeSphere( kRadius ), Vec3( 0.0f, kRadius, 0.0f ) );
	PhysicsActor& goes  = AddObject( MakeSphere( kRadius ), Vec3( 3.0f, kRadius, 0.0f ) );
	goes.SetRollingFriction( 0.0f );
	stops.SetAngularVelocity( Vec3( 0.0f, kSpin, 0.0f ) );
	goes.SetAngularVelocity( Vec3( 0.0f, kSpin, 0.0f ) );

	const float slowing = stops.GetCollider().GetRollingFriction() * 9.81f / ( 0.4f * kRadius * kRadius );
	RunSeconds( 2.0f );
	EXPECT_NEAR( stops.GetAngularVelocity().y, kSpin - slowing * 2.0f, 0.05f );
	RunSeconds( kSpin / slowing );
	EXPECT_NEAR( stops.GetAngularVelocity().Length(), 0.0f, 1e-3f );
	EXPECT_NEAR( goes.GetAngularVelocity().y, kSpin, 1e-3f );
}

// Note: The ball starts to roll when the tangent of the slope is the lever divided by the radius, at 5.7 degrees here
TEST_F( ContactConstraintSolverTests, RollingFrictionHoldsABallOnAGentleSlope )
{
	constexpr float kFriction = 0.05f;
	constexpr float kRadius   = 0.5f;

	for( const float angle : { 5.0f, 8.0f } )
	{
		SCOPED_TRACE( angle );
		const Vec3 euler( 0.0f, 0.0f, angle );
		const Vec3 place( 0.0f, angle * 10.0f, 0.0f );
		const Quat turn = GetQuatFromEuler( euler );
		AddStatic( MakeBox( Vec3( 30.0f, 1.0f, 5.0f ) ), place, euler );
		const Vec3    start = place + turn.Rotate( Vec3( 0.0f, 0.5f + kRadius, 0.0f ) );
		PhysicsActor& ball  = AddObject( MakeSphere( kRadius ), start );
		ball.SetRollingFriction( kFriction );
		RunSeconds( 2.0f );

		const float slope = ToRadians( angle );
		const float pull  = 9.81f * Max( sinf( slope ) - kFriction / kRadius * cosf( slope ), 0.0f ) / 1.4f;
		EXPECT_NEAR( ( ball.GetCentroid() - start ).Length(), pull * 2.0f, 0.02f );
	}
}

TEST_F( ContactConstraintSolverTests, RollingFrictionDoesNotSlowASlidingBox )
{
	AddFloor().SetRollingFriction( 0.0f );
	for( int i = 0; i < 2; ++i )
	{
		PhysicsActor& box = AddObject( MakeBox( Vec3( 1.0f, 0.4f, 1.0f ) ), Vec3( 0.0f, 0.2f, static_cast<float>( i ) * 5.0f ) );
		box.SetRollingFriction( i == 0 ? 0.0f : 0.1f );
		box.SetLinearVelocity( Vec3( 4.0f, 0.0f, 0.0f ) );
	}
	RunSeconds( 3.0f );
	EXPECT_NEAR( m_Objects[1]->GetCentroid().x, m_Objects[2]->GetCentroid().x, 0.01f );
}

// Note: A long body that leans, where a turn around one axis also turns it around the others
TEST_F( ContactConstraintSolverTests, RollingFrictionKeepsTheAngularMomentum )
{
	m_World.SetGravity( Vec3::V_Zero );
	PhysicsActor& ball    = AddObject( MakeSphere( 0.5f ), Vec3( -1.0f, 0.0f, 0.0f ) );
	PhysicsActor& capsule = AddObject( new_unique<CapsuleCollider>( 0.2f, 1.0f ), Vec3( 0.0f, 0.0f, 0.0f ), Vec3( 40.0f, 0.0f, 30.0f ) );
	SetRollingFriction( 0.1f );
	ball.SetLinearVelocity( Vec3( 2.0f, 0.0f, 0.0f ) );
	ball.SetAngularVelocity( Vec3( 10.0f, 5.0f, -3.0f ) );

	const Vec3 start = GetAngularMomentum( ball ) + GetAngularMomentum( capsule );
	RunSeconds( 1.0f );
	EXPECT_LT( ball.GetAngularVelocity().x, 9.5f );
	EXPECT_TRUE( IsClose( GetAngularMomentum( ball ) + GetAngularMomentum( capsule ), start, 0.01f ) );
}

TEST_F( ContactConstraintSolverTests, ALockedBallSlidesWithRollingFriction )
{
	AddFloor();
	PhysicsActor& ball = AddObject( MakeSphere( 0.5f ), Vec3( 0.0f, 0.5f, 0.0f ) );
	ball.SetLockedRotation( true, true, true );
	ball.SetLinearVelocity( Vec3( 3.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );

	// Note: Only the friction stops the ball
	EXPECT_NEAR( ball.GetCentroid().x, 3.0f * 3.0f / ( 2.0f * 0.5f * 9.81f ), 0.05f );
	EXPECT_EQ( ball.GetAngularVelocity(), Vec3::V_Zero );
}

// Note: The triangles next to the one under the cylinder would slow it down
TEST_F( ContactConstraintSolverTests, ACylinderKeepsRollingOverAMesh )
{
	constexpr float kSpeed = 2.0f;

	AddStatic( MakeMeshFloor(), Vec3::V_Zero );
	for( int i = 0; i < 4; ++i )
	{
		const Quat    turn    = GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ) * 15.0f - 20.0f, 0.0f ) );
		const Vec3    forward = turn.Rotate( Vec3::V_Right );
		PhysicsActor& rolling = AddObject( new_unique<CylinderCollider>( 0.5f, 0.6f ), Vec3::V_Zero );
		SetRollingFriction( 0.0f );
		rolling.SetInterpolatedPose( RigidTransform( Vec3( -8.0f, 0.5f, 0.0f ), turn * GetQuatFromEuler( Vec3( 90.0f, 0.0f, 0.0f ) ) ) );
		rolling.SetLinearVelocity( forward * Scalar( kSpeed ) );
		rolling.SetAngularVelocity( Cross( Vec3::V_Up, forward ) * Scalar( kSpeed / 0.5f ) );
		RunSeconds( 5.0f );
		EXPECT_NEAR( rolling.GetLinearVelocity().Dot( forward ), kSpeed, 0.02f ) << i;
		rolling.SetInterpolatedPose( RigidTransform( Vec3( 0.0f, 500.0f, 0.0f ), Quat::V_Identity ) );
	}
}

TEST_F( ContactConstraintSolverTests, AStackOfCylindersStaysStanding )
{
	constexpr int kCount = 8;

	AddFloor();
	for( int i = 0; i < kCount; ++i )
	{
		AddObject( new_unique<CylinderCollider>( 0.4f, 0.3f ), Vec3( 0.0f, 0.3f + static_cast<float>( i ) * 0.6f, 0.0f ), Vec3( 0.0f, static_cast<float>( i ) * 23.0f, 0.0f ) );
	}
	RunSeconds( 15.0f );
	for( int i = 0; i < kCount; ++i )
	{
		EXPECT_NEAR( m_Objects[i + 1]->GetCentroid().y, 0.3f + static_cast<float>( i ) * 0.6f, 0.01f ) << i;
	}
	EXPECT_LT( m_Objects[kCount]->GetLinearVelocity().Length(), 0.05f );
}

TEST_F( ContactConstraintSolverTests, APileSettlesOnTheFloorTheSameEveryTime )
{
	std::vector<Vec3> centers[2];
	for( std::vector<Vec3>& run : centers )
	{
		RemoveObjects();
		m_World.Reset();

		// Note: The floor is large enough for all the balls, as they have no rolling friction to stop them
		AddStatic( MakeBox( Vec3( 200.0f, 1.0f, 200.0f ) ), Vec3( 0.0f, -0.5f, 0.0f ) );
		for( int i = 0; i < 60; ++i )
		{
			const Vec3 place( static_cast<float>( i % 4 ) * 0.7f, 1.0f + static_cast<float>( i / 8 ) * 1.2f, static_cast<float>( i % 8 / 4 ) * 0.7f );
			AddObject( i % 2 == 0 ? MakeBox( Vec3( 0.6f, 0.4f, 0.5f ) ) : MakeSphere( 0.25f ), place, Vec3( i * 31.0f, i * 17.0f, i * 7.0f ) );
		}
		RunSeconds( 8.0f );
		for( PhysicsActor* object : m_Objects )
		{
			run.push_back( object->GetCentroid() );
			EXPECT_GT( object->GetCentroid().y, object == m_Objects[0] ? -1.0f : 0.15f );
		}
		EXPECT_LT( GetDeepest(), 0.005f );
	}
	EXPECT_TRUE( centers[0] == centers[1] );
}

TEST_F( ContactConstraintSolverTests, AHullRestsOnItsFlatBaseAndKeepsItsContacts )
{
	const shared<CollisionHull> dome = MakeDome();
	const MassProperties&       mass = dome->GetMass();
	for( const bool bMesh : { false, true } )
	{
		SCOPED_TRACE( bMesh );
		PhysicsWorld world;
		AddActor( world, bMesh ? MakeMeshFloor() : MakeBox( Vec3( 50.0f, 0.0f, 50.0f ) ), RigidTransform(), BodyType::Static );
		PhysicsActor& object = AddActor( world, new_unique<HullCollider>( dome ), RigidTransform( Vec3( 0.1f, 0.2f, 0.3f ), Quat::V_Identity ) );

		const int kSettleSteps = 120;
		for( int i = 0; i < kSettleSteps; ++i )
		{
			world.Update( world.GetStepTime() );
		}
		std::set<ContactFeature> features;
		for( const Contact& contact : world.GetContacts() )
		{
			EXPECT_GE( contact.manifold.pointCount, 3u );
			for( const ContactPoint& point : contact.manifold.points )
			{
				features.insert( point.feature );
			}
		}
		EXPECT_EQ( world.GetContacts().size(), 1u );
		EXPECT_GE( features.size(), 3u );

		const Vec3 rested = object.GetCentroid();
		for( int i = 0; i < 600; ++i )
		{
			world.Update( world.GetStepTime() );
			for( const Contact& contact : world.GetContacts() )
			{
				for( u32 j = 0; j < contact.manifold.pointCount; ++j )
				{
					ASSERT_TRUE( features.contains( contact.manifold.points[j].feature ) ) << i;
				}
			}
		}
		EXPECT_NEAR( rested.y, mass.centroid.y, 0.01f );
		EXPECT_TRUE( IsClose( object.GetCentroid(), rested, 1e-3f ) );
		EXPECT_LT( object.GetLinearVelocity().Length(), 1e-3f );
		EXPECT_LT( object.GetAngularVelocity().Length(), 1e-3f );
	}
}

TEST_F( ContactConstraintSolverTests, APileOfHullsSettles )
{
	AddFloor();
	const shared<CollisionHull> dome = MakeDome();
	for( int i = 0; i < 24; ++i )
	{
		const Vec3 place( static_cast<float>( i % 2 ) * 0.7f, 0.8f + static_cast<float>( i / 4 ) * 1.1f, static_cast<float>( i / 2 % 2 ) * 0.7f );
		AddObject( new_unique<HullCollider>( dome ), place, Vec3( static_cast<float>( i ) * 37.0f, static_cast<float>( i ) * 61.0f, 0.0f ) );
	}
	RunSeconds( 12.0f );
	EXPECT_LT( GetDeepest(), 0.002f );
	for( PhysicsActor* object : m_Objects )
	{
		EXPECT_LT( object->GetLinearVelocity().Length(), 0.1f );
		EXPECT_GT( object->GetCentroid().y, -1.0f );
	}
}
