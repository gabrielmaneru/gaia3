#pragma once

#include <physics/physicsActor.h>
#include <physics/physicsEntity.h>
#include <physics/physicsWorld.h>

#include <utility>

// Ignores what it is told, for tests to override what they look at
class TestPhysicsEntity : public PhysicsEntity
{
public:
	void SetPoseFromPhysics( const RigidTransform& pose ) override {}
	void OnCollisionStarted( u32 body, PhysicsActor& other, u32 otherBody ) override {}
	void OnCollisionEnded( u32 body, PhysicsActor& other, u32 otherBody ) override {}
};

// Note: With one body
inline PhysicsActor& AddActor( PhysicsWorld& world, unique<Collider> collider, const RigidTransform& place = RigidTransform(), BodyType type = BodyType::Dynamic, float mass = 1.0f )
{
	PhysicsActor& actor = *world.CreateActor();
	actor.SetBodyType( type );
	actor.SetMass( mass );
	actor.SetInterpolatedPose( place );
	actor.SetCollider( std::move( collider ) );
	return actor;
}

// Note: The one that has the body
inline PhysicsActor& FindActor( const PhysicsWorld& world, const RigidBody& body )
{
	for( const unique<PhysicsActor>& actor : world.GetActors() )
	{
		for( u32 i = 0; i < actor->GetBodyCount(); ++i )
		{
			if( &actor->GetBody( i ) == &body )
				return *actor;
		}
	}
	return *world.GetActors().front();
}

inline void DestroyActors( PhysicsWorld& world )
{
	while( !world.GetActors().empty() )
	{
		world.DestroyActor( world.GetActors().back().get() );
	}
}
