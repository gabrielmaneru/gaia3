#pragma once

#include "../testActors.h"

#include <gtest/gtest.h>

#include <math.h>
#include <utility>
#include <vector>

// What the tests of every joint share: a world with actors of one body each
class JointTests : public testing::Test
{
protected:
	RigidBody& AddObject( unique<Collider> collider, const RigidTransform& place, float mass = 1.0f, BodyType type = BodyType::Dynamic )
	{
		m_Objects.push_back( &AddActor( m_World, std::move( collider ), place, type, mass ) );
		return m_Objects.back()->GetBody();
	}

	// Note: Also takes out their joints
	void RemoveObjects()
	{
		for( PhysicsActor* object : m_Objects )
		{
			m_World.DestroyActor( object );
		}
		m_Objects.clear();
	}

	// Note: To the actor of its second body
	template <typename TJoint>
	TJoint& AddJoint( unique<TJoint> joint )
	{
		PhysicsActor& actor = FindActor( m_World, *joint->GetSecond() );
		return actor.AddJoint( std::move( joint ) );
	}
	void RemoveJoint( Joint& joint ) { FindActor( m_World, *joint.GetSecond() ).RemoveJoint( joint ); }

	void RunSeconds( float seconds )
	{
		const int steps = static_cast<int>( roundf( seconds / m_World.GetStepTime() ) );
		for( int i = 0; i < steps; ++i )
		{
			m_World.Update( m_World.GetStepTime() );
		}
	}

	// Note: How far apart the points it holds together are
	static float GetStretch( const Joint& joint )
	{
		return ( joint.GetSecondWorldFrame().position - joint.GetFirstWorldFrame().position ).Length();
	}

	PhysicsWorld               m_World;
	std::vector<PhysicsActor*> m_Objects;
};
