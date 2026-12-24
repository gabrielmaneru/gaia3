#pragma once

#include "../testActors.h"

#include <gtest/gtest.h>

#include <math.h>
#include <utility>
#include <vector>

// Shared by the tests of all the joints: a world, and actors with one body each
class JointTests : public testing::Test
{
protected:
	PhysicsActor& AddObject( unique<Collider> collider, const RigidTransform& place, float mass = 1.0f, BodyType type = BodyType::Dynamic )
	{
		m_Objects.push_back( &AddActor( m_World, std::move( collider ), place, type, mass ) );
		return *m_Objects.back();
	}

	// Note: Also removes their joints
	void RemoveObjects()
	{
		for( PhysicsActor* object : m_Objects )
		{
			m_World.DestroyActor( object );
		}
		m_Objects.clear();
	}

	// Note: The actor of the second body owns the joint
	template <typename TJoint>
	TJoint& AddJoint( unique<TJoint> joint )
	{
		PhysicsActor& actor = *joint->GetSecond()->GetActor();
		return actor.AddJoint( std::move( joint ) );
	}
	void RemoveJoint( Joint& joint ) { joint.GetSecond()->GetActor()->RemoveJoint( joint ); }

	void RunSeconds( float seconds )
	{
		const int steps = static_cast<int>( roundf( seconds / m_World.GetStepTime() ) );
		for( int i = 0; i < steps; ++i )
		{
			m_World.Update( m_World.GetStepTime() );
		}
	}

	// Note: The distance between the two points that the joint holds together
	static float GetStretch( const Joint& joint )
	{
		return ( joint.GetSecondWorldFrame().position - joint.GetFirstWorldFrame().position ).Length();
	}

	PhysicsWorld               m_World;
	std::vector<PhysicsActor*> m_Objects;
};
