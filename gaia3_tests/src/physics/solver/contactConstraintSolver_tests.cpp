#include "testAsserts.h"

#include <physics/physicsWorld.h>

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>
#include <physics/collider.h>
#include <physics/rigidBody.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <math.h>
#include <set>
#include <vector>

namespace
{
constexpr float kStep = 1.0f / PhysicsWorld::kDefaultStepRate;

struct Object
{
	RigidBody body;
	Collider  collider;
};

ColliderShape MakeBox( const Vec3& size )
{
	ColliderShape shape;
	shape.type     = ColliderType::Box;
	shape.halfSize = size * Scalar( 0.5f );
	return shape;
}

ColliderShape MakeSphere( float radius )
{
	ColliderShape shape;
	shape.type   = ColliderType::Sphere;
	shape.radius = radius;
	return shape;
}

// Note: A dome of a few corners over a flat base, or several side by side
ColliderShape MakeHull( int pieceCount )
{
	std::vector<ConvexHull> pieces;
	for( int piece = 0; piece < pieceCount; ++piece )
	{
		constexpr int     kSides = 8;
		const Vec3        middle( ( static_cast<float>( piece ) - static_cast<float>( pieceCount - 1 ) * 0.5f ) * 1.5f, 0.0f, 0.0f );
		std::vector<Vec3> points = { middle + Vec3( 0.0f, 0.6f, 0.0f ) };
		for( int i = 0; i < kSides; ++i )
		{
			const Vec3 around = GetQuatFromEuler( Vec3( 0.0f, 360.0f / kSides * static_cast<float>( i ), 0.0f ) ).Rotate( Vec3( 0.5f, 0.0f, 0.0f ) );
			points.push_back( middle + around );
			points.push_back( middle + around * Scalar( 0.8f ) + Vec3( 0.0f, 0.4f, 0.0f ) );
		}
		pieces.push_back( ConvexHull( points ) );
	}

	ColliderShape shape;
	shape.type = ColliderType::Hull;
	shape.hull = new_shared<CollisionHull>( pieces );
	return shape;
}

// Note: Flat, its top at zero, of many triangles
ColliderShape MakeMeshFloor()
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

	ColliderShape shape;
	shape.type = ColliderType::Mesh;
	shape.mesh = new_shared<CollisionMesh>( positions, indices );
	return shape;
}

Vec3 GetMomentum( const RigidBody& body )
{
	return body.GetLinearVelocity() * Scalar( body.GetMass() );
}

// Note: Around the world's origin
Vec3 GetAngularMomentum( const RigidBody& body )
{
	const Quat orientation = body.GetOrientation();
	return orientation.Rotate( orientation.Inverse().Rotate( body.GetAngularVelocity() ) * body.GetInertia() ) + Cross( body.GetCenter(), GetMomentum( body ) );
}

class ContactConstraintSolverTests : public testing::Test
{
protected:
	Object& AddObject( const ColliderShape& shape, const Vec3& position, const Vec3& euler = Vec3::V_Zero, BodyType type = BodyType::Dynamic )
	{
		Object& object = *m_Objects.emplace_back( new_unique<Object>() );
		object.body.SetType( type );
		object.body.SetMassAndInertia( 1.0f, shape.GetInertia( 1.0f ) );
		object.body.Place( RigidTransform( position, GetQuatFromEuler( euler ) ) );
		object.collider.SetShape( shape );
		object.collider.SetBody( &object.body );
		m_World.AddBody( &object.body );
		m_World.AddCollider( &object.collider );
		return object;
	}

	Object& AddStatic( const ColliderShape& shape, const Vec3& position, const Vec3& euler = Vec3::V_Zero ) { return AddObject( shape, position, euler, BodyType::Static ); }

	// Note: Its top at zero
	Object& AddFloor() { return AddStatic( MakeBox( Vec3( 50.0f, 1.0f, 50.0f ) ), Vec3( 0.0f, -0.5f, 0.0f ) ); }

	void RunSteps( int count )
	{
		for( int i = 0; i < count; ++i )
		{
			m_World.Update( m_World.GetStepTime() );
		}
	}

	void RunSeconds( float seconds ) { RunSteps( static_cast<int>( roundf( seconds / m_World.GetStepTime() ) ) ); }

	float GetDeepest() const
	{
		float deepest = 0.0f;
		for( const Contact& contact : m_World.GetContacts() )
		{
			deepest = Max( deepest, contact.manifold.GetDepth() );
		}
		return deepest;
	}

	PhysicsWorld                m_World;
	std::vector<unique<Object>> m_Objects;
};
} // namespace

TEST_F( ContactConstraintSolverTests, ARestingBoxStaysPut )
{
	AddFloor();
	Object& box = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ), Vec3( 0.0f, 30.0f, 0.0f ) );
	RunSeconds( 1.0f );
	const Vec3 rested = box.body.GetCenter();
	EXPECT_NEAR( rested.y, 0.5f, 0.01f );

	RunSeconds( 10.0f );
	EXPECT_TRUE( IsClose( box.body.GetCenter(), rested, 1e-3f ) );
	EXPECT_NEAR( rested.x, 0.0f, 1e-3f );
	EXPECT_NEAR( rested.z, 0.0f, 1e-3f );
	EXPECT_LT( box.body.GetLinearVelocity().Length(), 1e-3f );
	EXPECT_LT( box.body.GetAngularVelocity().Length(), 1e-3f );
}

TEST_F( ContactConstraintSolverTests, EveryShapeRestsOnABoxAndOnAMesh )
{
	ColliderShape capsule;
	capsule.type       = ColliderType::Capsule;
	capsule.radius     = 0.4f;
	capsule.halfHeight = 0.5f;
	for( const ColliderShape& floor : { MakeBox( Vec3( 20.0f, 0.0f, 20.0f ) ), MakeMeshFloor() } )
	{
		PhysicsWorld world;
		Collider     ground;
		ground.SetShape( floor );
		world.AddCollider( &ground );

		Object              objects[3];
		const float         heights[] = { 0.5f, 0.5f, 0.4f };
		const Vec3          eulers[]  = { Vec3::V_Zero, Vec3::V_Zero, Vec3( 0.0f, 0.0f, 90.0f ) };
		const ColliderShape shapes[]  = { MakeSphere( 0.5f ), MakeBox( Vec3::V_One ), capsule };
		for( int i = 0; i < 3; ++i )
		{
			objects[i].body.SetMassAndInertia( 1.0f, shapes[i].GetInertia( 1.0f ) );
			objects[i].body.Place( RigidTransform( Vec3( i * 3.0f - 3.0f, 1.0f, 0.3f ), GetQuatFromEuler( eulers[i] ) ) );
			objects[i].collider.SetShape( shapes[i] );
			objects[i].collider.SetBody( &objects[i].body );
			world.AddBody( &objects[i].body );
			world.AddCollider( &objects[i].collider );
		}
		for( int i = 0; i < 300; ++i )
		{
			world.Update( kStep );
		}
		for( int i = 0; i < 3; ++i )
		{
			EXPECT_TRUE( IsClose( objects[i].body.GetCenter(), Vec3( i * 3.0f - 3.0f, heights[i], 0.3f ), 0.01f ) ) << i;
			EXPECT_LT( objects[i].body.GetLinearVelocity().Length(), 0.01f ) << i;
		}
	}
}

TEST_F( ContactConstraintSolverTests, ABounceKeepsItsRestitution )
{
	AddFloor();
	constexpr float kDrop = 2.0f;
	for( const float restitution : { 0.0f, 0.5f, 0.8f, 1.0f } )
	{
		Object& ball = AddObject( MakeSphere( 0.5f ), Vec3( restitution * 10.0f, 0.5f + kDrop, 0.0f ) );
		ball.collider.SetRestitution( restitution );

		float highest = 0.0f;
		bool  bHit    = false;
		for( int i = 0; i < 180; ++i )
		{
			RunSteps( 1 );
			const float height = ball.body.GetCenter().y - 0.5f;
			const float up     = ball.body.GetLinearVelocity().y;

			// Note: Up to the top of the first bounce
			if( bHit && up < 0.0f )
				break;

			bHit    = bHit || ( height < 0.5f && up >= 0.0f );
			highest = bHit ? Max( highest, height ) : 0.0f;
		}
		EXPECT_TRUE( bHit ) << restitution;
		EXPECT_NEAR( highest, kDrop * restitution * restitution, 0.15f ) << restitution;
	}
}

// Note: Half the weight holds a box on a slope of up to 26.6 degrees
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
		Object& box = AddObject( MakeBox( Vec3( 1.0f, 0.5f, 1.0f ) ), place + up * Scalar( 0.249f ), Vec3( 0.0f, 0.0f, degrees ) );

		m_World.SetGravity( Vec3( 0.0f, -10.0f, 0.0f ) );
		RunSeconds( 2.0f );
		const float angle    = ToRadians( degrees );
		const float expected = Max( 10.0f * ( sinf( angle ) - kFriction * cosf( angle ) ), 0.0f );
		EXPECT_NEAR( box.body.GetLinearVelocity().Dot( along ), expected * 2.0f, 0.05f + expected * 0.05f ) << degrees;
		EXPECT_NEAR( ( box.body.GetCenter() - place ).Dot( along ), expected * 2.0f, 0.02f + expected * 0.1f ) << degrees;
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
		const RigidBody& body = m_Objects[i + 1]->body;
		EXPECT_TRUE( IsClose( body.GetCenter(), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ), 0.1f ) ) << i;
		EXPECT_GT( body.GetOrientation().Rotate( Vec3::V_Up ).y, 0.999f ) << i;
		EXPECT_LT( body.GetLinearVelocity().Length(), 0.01f ) << i;
	}
}

TEST_F( ContactConstraintSolverTests, WarmStartingHoldsAStack )
{
	float deepest[2];
	for( const bool bWarmStart : { false, true } )
	{
		for( const unique<Object>& object : m_Objects )
		{
			m_World.RemoveCollider( &object->collider );
			m_World.RemoveBody( &object->body );
		}
		m_Objects.clear();

		m_World.SetSolverSettings( SolverSettings{ 4, bWarmStart } );
		AddFloor();
		for( int i = 0; i < 8; ++i )
		{
			AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f + static_cast<float>( i ), 0.0f ) );
		}
		RunSeconds( 5.0f );
		deepest[bWarmStart] = GetDeepest();
	}
	EXPECT_LT( deepest[true], 0.02f );
	EXPECT_LT( deepest[true], deepest[false] * 0.5f );
}

// Note: One edge over another, which balance for a while. The contact has to keep its feature and what it pushed with
TEST_F( ContactConstraintSolverTests, EdgesThatCrossKeepTheirContactBetweenSteps )
{
	const float top = sqrtf( 0.5f );
	AddStatic( MakeBox( Vec3::V_One ), Vec3( 0.0f, -top, 0.0f ), Vec3( 0.0f, 0.0f, 45.0f ) );
	Object& box = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, top - 0.004f, 0.0f ), Vec3( 45.0f, 0.0f, 0.0f ) );

	RunSteps( 1 );
	ASSERT_EQ( m_World.GetContacts().size(), 1u );
	const u64 feature = m_World.GetContacts()[0].manifold.points[0].feature;
	for( int i = 0; i < 30; ++i )
	{
		RunSteps( 1 );
		ASSERT_EQ( m_World.GetContacts().size(), 1u ) << i;
		const Contact& contact = m_World.GetContacts()[0];
		ASSERT_EQ( contact.manifold.pointCount, 1u ) << i;
		EXPECT_EQ( contact.manifold.points[0].feature, feature ) << i;

		// Note: Just its weight, every substep
		EXPECT_NEAR( contact.impulses[0].normal, -m_World.GetGravity().y * kStep / static_cast<float>( m_World.GetSolverSettings().substeps ), 0.002f ) << i;
	}
	EXPECT_NEAR( box.body.GetCenter().y, top, 0.01f );
}

TEST_F( ContactConstraintSolverTests, AHitKeepsTheMomentum )
{
	m_World.SetGravity( Vec3::V_Zero );
	Object& first  = AddObject( MakeBox( Vec3( 1.0f, 2.0f, 0.5f ) ), Vec3( -2.0f, 0.3f, 0.1f ), Vec3( 10.0f, 20.0f, 30.0f ) );
	Object& second = AddObject( MakeBox( Vec3::V_One ), Vec3( 2.0f, 0.0f, 0.0f ), Vec3( 40.0f, 10.0f, 0.0f ) );
	second.body.SetMassAndInertia( 3.0f, second.collider.GetShape().GetInertia( 3.0f ) );
	first.body.SetLinearVelocity( Vec3( 4.0f, 0.0f, 0.0f ) );
	second.body.SetLinearVelocity( Vec3( -1.0f, 0.0f, 0.0f ) );
	second.body.SetAngularVelocity( Vec3( 0.0f, 1.0f, 0.0f ) );

	const Vec3 momentum        = GetMomentum( first.body ) + GetMomentum( second.body );
	const Vec3 angularMomentum = GetAngularMomentum( first.body ) + GetAngularMomentum( second.body );
	RunSeconds( 3.0f );
	EXPECT_GT( ( first.body.GetLinearVelocity() - Vec3( 4.0f, 0.0f, 0.0f ) ).Length(), 1.0f );
	EXPECT_TRUE( IsClose( GetMomentum( first.body ) + GetMomentum( second.body ), momentum, 1e-3f ) );
	EXPECT_TRUE( IsClose( GetAngularMomentum( first.body ) + GetAngularMomentum( second.body ), angularMomentum, 0.15f ) );
}

TEST_F( ContactConstraintSolverTests, EqualBallsSwapTheirSpeeds )
{
	m_World.SetGravity( Vec3::V_Zero );
	Object& first  = AddObject( MakeSphere( 0.5f ), Vec3( -2.0f, 0.0f, 0.0f ) );
	Object& second = AddObject( MakeSphere( 0.5f ), Vec3::V_Zero );
	first.collider.SetRestitution( 1.0f );
	first.body.SetLinearVelocity( Vec3( 3.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_TRUE( IsClose( first.body.GetLinearVelocity(), Vec3::V_Zero, 1e-3f ) );
	EXPECT_TRUE( IsClose( second.body.GetLinearVelocity(), Vec3( 3.0f, 0.0f, 0.0f ), 1e-3f ) );
}

TEST_F( ContactConstraintSolverTests, AKinematicBodyPushesWithoutSlowing )
{
	AddFloor();
	Object& pusher = AddObject( MakeBox( Vec3::V_One ), Vec3( -2.0f, 0.6f, 0.0f ), Vec3::V_Zero, BodyType::Kinematic );
	Object& box    = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ) );
	pusher.body.SetLinearVelocity( Vec3( 2.0f, 0.0f, 0.0f ) );
	RunSeconds( 3.0f );
	EXPECT_TRUE( IsClose( pusher.body.GetCenter(), Vec3( 4.0f, 0.6f, 0.0f ), 1e-3f ) );
	EXPECT_NEAR( box.body.GetCenter().x, 5.0f, 0.05f );
	EXPECT_NEAR( box.body.GetLinearVelocity().x, 2.0f, 0.05f );
}

TEST_F( ContactConstraintSolverTests, AMovingPlatformCarriesWhatIsOnIt )
{
	Object& platform = AddObject( MakeBox( Vec3( 4.0f, 1.0f, 4.0f ) ), Vec3( 0.0f, -0.5f, 0.0f ), Vec3::V_Zero, BodyType::Kinematic );
	Object& box      = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ) );
	platform.body.SetLinearVelocity( Vec3( 1.0f, 0.0f, 0.0f ) );
	RunSeconds( 4.0f );
	EXPECT_NEAR( box.body.GetLinearVelocity().x, 1.0f, 1e-3f );
	EXPECT_NEAR( box.body.GetCenter().x, 4.0f, 0.15f );
}

TEST_F( ContactConstraintSolverTests, AStaticBodyPushesNothingWithItsVelocity )
{
	Object& floor = AddFloor();
	floor.body.SetLinearVelocity( Vec3( 5.0f, 5.0f, 0.0f ) );
	Object& box = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.0f, 0.5f, 0.0f ) );
	RunSeconds( 1.0f );
	EXPECT_TRUE( IsClose( box.body.GetCenter(), Vec3( 0.0f, 0.5f, 0.0f ), 0.01f ) );
}

TEST_F( ContactConstraintSolverTests, ADeepOverlapComesApartWithoutThrowing )
{
	m_World.SetGravity( Vec3::V_Zero );
	Object& first  = AddObject( MakeBox( Vec3::V_One ), Vec3::V_Zero );
	Object& second = AddObject( MakeBox( Vec3::V_One ), Vec3( 0.1f, 0.6f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_LT( GetDeepest(), 0.01f );
	EXPECT_NEAR( second.body.GetCenter().y - first.body.GetCenter().y, 1.0f, 0.03f );
	EXPECT_TRUE( IsClose( first.body.GetLinearVelocity(), Vec3::V_Zero, 0.01f ) );
	EXPECT_TRUE( IsClose( second.body.GetLinearVelocity(), Vec3::V_Zero, 0.01f ) );
}

TEST_F( ContactConstraintSolverTests, NothingTripsOnTheEdgesInsideAFloor )
{
	AddStatic( MakeMeshFloor(), Vec3::V_Zero );
	Object& ball = AddObject( MakeSphere( 0.5f ), Vec3( -8.0f, 0.499f, 0.21f ) );
	Object& box  = AddObject( MakeBox( Vec3::V_One ), Vec3( -8.0f, 0.499f, 4.21f ), Vec3( 0.0f, 20.0f, 0.0f ) );
	for( Object* object : { &ball, &box } )
	{
		object->collider.SetFriction( 0.0f );
		object->body.SetLinearVelocity( Vec3( 5.0f, 0.0f, 0.3f ) );
	}
	for( int i = 0; i < 180; ++i )
	{
		RunSteps( 1 );
		for( const Object* object : { &ball, &box } )
		{
			ASSERT_NEAR( object->body.GetCenter().y, 0.5f, 0.01f ) << i;
			ASSERT_TRUE( IsClose( object->body.GetLinearVelocity(), Vec3( 5.0f, 0.0f, 0.3f ), 0.01f ) ) << i;
		}
	}
}

// Note: Rolling, a ball ends at five sevenths of the speed it started sliding at
TEST_F( ContactConstraintSolverTests, FrictionTurnsASlidingBallIntoARollingOne )
{
	AddFloor();
	Object& ball = AddObject( MakeSphere( 0.5f ), Vec3( 0.0f, 0.5f, 0.0f ) );
	ball.body.SetLinearVelocity( Vec3( 7.0f, 0.0f, 0.0f ) );
	RunSeconds( 2.0f );
	EXPECT_NEAR( ball.body.GetLinearVelocity().x, 5.0f, 0.05f );
	EXPECT_NEAR( ball.body.GetAngularVelocity().z, -10.0f, 0.1f );
}

TEST_F( ContactConstraintSolverTests, APileSettlesOnTheFloorTheSameEveryTime )
{
	std::vector<Vec3> centers[2];
	for( std::vector<Vec3>& run : centers )
	{
		for( const unique<Object>& object : m_Objects )
		{
			m_World.RemoveCollider( &object->collider );
			m_World.RemoveBody( &object->body );
		}
		m_Objects.clear();
		m_World.Reset();

		AddFloor();
		for( int i = 0; i < 60; ++i )
		{
			const Vec3 place( static_cast<float>( i % 4 ) * 0.7f, 1.0f + static_cast<float>( i / 8 ) * 1.2f, static_cast<float>( i % 8 / 4 ) * 0.7f );
			AddObject( i % 2 == 0 ? MakeBox( Vec3( 0.6f, 0.4f, 0.5f ) ) : MakeSphere( 0.25f ), place, Vec3( i * 31.0f, i * 17.0f, i * 7.0f ) );
		}
		RunSeconds( 8.0f );
		for( const unique<Object>& object : m_Objects )
		{
			run.push_back( object->body.GetCenter() );
			EXPECT_GT( object->body.GetCenter().y, object == m_Objects[0] ? -1.0f : 0.15f );
		}
		EXPECT_LT( GetDeepest(), 0.05f );
	}
	EXPECT_TRUE( centers[0] == centers[1] );
}

TEST_F( ContactConstraintSolverTests, AHullRestsOnItsFlatBaseAndKeepsItsContacts )
{
	// Note: The body turns as the hull's inertia says, so its base isn't along its own axes
	for( const int pieceCount : { 1, 2 } )
	{
		SCOPED_TRACE( pieceCount );
		const ColliderShape   shape = MakeHull( pieceCount );
		const MassProperties& mass  = shape.hull->GetMass();
		for( const ColliderShape& floor : { MakeBox( Vec3( 50.0f, 0.0f, 50.0f ) ), MakeMeshFloor() } )
		{
			SCOPED_TRACE( static_cast<int>( floor.type ) );
			PhysicsWorld world;
			Object       ground;
			Object       object;
			ground.body.SetType( BodyType::Static );
			ground.collider.SetShape( floor );
			object.body.SetMassAndInertia( 1.0f, shape.GetInertia( 1.0f ) );
			object.body.Place( RigidTransform( Vec3( 0.1f, mass.center.y + 0.2f, 0.3f ), mass.axes ) );
			object.collider.SetShape( shape );
			for( Object* added : { &ground, &object } )
			{
				added->collider.SetBody( &added->body );
				world.AddBody( &added->body );
				world.AddCollider( &added->collider );
			}

			const int kSettleSteps = 120;
			for( int i = 0; i < kSettleSteps; ++i )
			{
				world.Update( world.GetStepTime() );
			}
			std::set<u64> features;
			for( const Contact& contact : world.GetContacts() )
			{
				EXPECT_GE( contact.manifold.pointCount, 3u );
				for( const ContactPoint& point : contact.manifold.points )
				{
					features.insert( point.feature );
				}
			}
			EXPECT_EQ( world.GetContacts().size(), static_cast<u64>( pieceCount ) );
			EXPECT_GE( features.size(), static_cast<u64>( pieceCount ) * 3u );

			const Vec3 rested = object.body.GetCenter();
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
			EXPECT_NEAR( rested.y, mass.center.y, 0.01f );
			EXPECT_TRUE( IsClose( object.body.GetCenter(), rested, 1e-3f ) );
			EXPECT_LT( object.body.GetLinearVelocity().Length(), 1e-3f );
			EXPECT_LT( object.body.GetAngularVelocity().Length(), 1e-3f );
			for( Object* added : { &ground, &object } )
			{
				world.RemoveCollider( &added->collider );
				world.RemoveBody( &added->body );
			}
		}
	}
}

TEST_F( ContactConstraintSolverTests, APileOfHullsSettles )
{
	AddFloor();
	const ColliderShape shape = MakeHull( 1 );
	for( int i = 0; i < 24; ++i )
	{
		const Vec3 place( static_cast<float>( i % 2 ) * 0.7f, 0.8f + static_cast<float>( i / 4 ) * 1.1f, static_cast<float>( i / 2 % 2 ) * 0.7f );
		AddObject( shape, place, Vec3( static_cast<float>( i ) * 37.0f, static_cast<float>( i ) * 61.0f, 0.0f ) );
	}
	RunSeconds( 12.0f );
	EXPECT_LT( GetDeepest(), 0.03f );
	for( const unique<Object>& object : m_Objects )
	{
		EXPECT_LT( object->body.GetLinearVelocity().Length(), 0.1f );
		EXPECT_GT( object->body.GetCenter().y, -1.0f );
	}
}
