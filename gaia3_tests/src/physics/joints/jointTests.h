#pragma once

#include <core/types.h>
#include <physics/collider/collider.h>
#include <physics/joints/joint.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <gtest/gtest.h>

#include <math.h>
#include <utility>
#include <vector>

// What the tests of every joint share: a world with bodies of one collider each
class JointTests : public testing::Test
{
protected:
	struct Object
	{
		RigidBody        body;
		unique<Collider> collider;
	};

	RigidBody& AddObject( unique<Collider> collider, const RigidTransform& place, float mass = 1.0f, BodyType type = BodyType::Dynamic )
	{
		Object& object  = *m_Objects.emplace_back( new_unique<Object>() );
		object.collider = std::move( collider );
		object.collider->SetBody( &object.body );
		object.body.SetType( type );
		object.body.SetMassProperties( mass, object.collider->GetMassProperties() );
		object.body.Place( place );
		m_World.AddBody( &object.body );
		m_World.AddCollider( object.collider.get() );
		return object.body;
	}

	// Note: Also takes out their joints
	void RemoveObjects()
	{
		for( const unique<Object>& object : m_Objects )
		{
			m_World.RemoveCollider( object->collider.get() );
			m_World.RemoveBody( &object->body );
		}
		m_Objects.clear();
	}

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
		return ( joint.GetSecondPlace().position - joint.GetFirstPlace().position ).Length();
	}

	PhysicsWorld                m_World;
	std::vector<unique<Object>> m_Objects;
};
