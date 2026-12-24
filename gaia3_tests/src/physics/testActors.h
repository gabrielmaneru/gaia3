#pragma once

#include <core/math/matrixTransforms.h>
#include <core/physics/collider/collider.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsEntity.h>
#include <core/physics/physicsWorld.h>

#include <utility>

// An entity that ignores what the physics tells it. The tests override what they need
class TestPhysicsEntity : public PhysicsEntity
{
public:
	void SetPoseFromPhysics( const RigidTransform& pose ) override {}
	void OnCollisionStarted( PhysicsActor& other ) override {}
	void OnCollisionEnded( PhysicsActor& other ) override {}
};

// A collider that touches nothing, and only gives its body some mass properties
class MassCollider : public Collider
{
public:
	explicit MassCollider( const MassProperties& properties )
	    : m_Properties( properties )
	{
	}

	ColliderType   GetType() const override { return ColliderType::Hull; }
	void           GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const override {}
	bool           IsEmpty() const override { return true; }
	BoundingBox    GetBounds() const override { return BoundingBox{ Vec3::V_Zero, Vec3::V_Zero }; }
	MassProperties GetMassProperties() const override { return m_Properties; }
	Vec3           GetCentroid() const override { return m_Properties.centroid; }
	bool           Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const override { return false; }

private:
	MassProperties m_Properties;
};

inline void SetMassProperties( PhysicsActor& actor, float mass, const MassProperties& properties )
{
	actor.SetMass( mass );
	actor.SetCollider( new_unique<MassCollider>( properties ) );
}

// Note: Makes an actor with one body
inline PhysicsActor& AddActor( PhysicsWorld& world, unique<Collider> collider, const RigidTransform& place = RigidTransform(), BodyType type = BodyType::Dynamic, float mass = 1.0f )
{
	PhysicsActor& actor = *world.CreateActor();
	actor.SetBodyType( type );
	actor.SetMass( mass );
	actor.SetInterpolatedPose( place );
	actor.SetCollider( std::move( collider ) );
	return actor;
}

inline RigidTransform GetPlaceForJoint( const PhysicsActor* first, const PhysicsActor* second, const RigidTransform& place )
{
	const PhysicsActor& actor = first != nullptr ? *first : *second;
	return UnTransform( actor.GetPose(), place );
}

// Note: Makes a joint between two actors with one body, or between one and the world, at a place in the world
template <typename TJoint>
unique<TJoint> MakeJointAt( PhysicsActor* first, PhysicsActor* second, const RigidTransform& place )
{
	return new_unique<TJoint>( first, 0, second, 0, GetPlaceForJoint( first, second, place ) );
}

template <typename TJoint>
unique<TJoint> MakeJointAt( PhysicsActor* first, PhysicsActor* second, const Vec3& onFirst, const Vec3& onSecond )
{
	const Vec3 start = GetPlaceForJoint( first, second, RigidTransform( onFirst, Quat::V_Identity ) ).position;
	const Vec3 end   = GetPlaceForJoint( first, second, RigidTransform( onSecond, Quat::V_Identity ) ).position;
	return new_unique<TJoint>( first, 0, second, 0, start, end );
}

inline void DestroyActors( PhysicsWorld& world )
{
	while( !world.GetActors().empty() )
	{
		world.DestroyActor( world.GetActors().back().get() );
	}
}
