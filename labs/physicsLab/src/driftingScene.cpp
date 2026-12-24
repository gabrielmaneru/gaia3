#include "driftingScene.h"

#include "labEntities.h"

#include <app/components/physicsComponent.h>
#include <app/scene/entity.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsWorld.h>
#include <core/utils/color.h>

#include <math.h>
#include <random>

namespace
{
// Note: Half the size of the room
constexpr float kRoom = 4.0f;
} // namespace

void DriftingScene::AddDrifting( int count )
{
	GetWorld().SetGravity( Vec3::V_Zero );

	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	auto                                  makeVector = [&]() { return Vec3( unit( random ), unit( random ), unit( random ) ); };

	constexpr ColliderType kTypes[] = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule };
	for( int i = 0; i < count; ++i )
	{
		const Vec3  place   = makeVector() * Scalar( kRoom );
		const Vec3  degrees = makeVector() * Scalar( 180.0f );
		const float size    = 0.8f + 0.3f * unit( random );
		Entity&     entity  = Keep( AddLabShape( kTypes[i % 3], size, RigidTransform( place, GetQuatFromEuler( degrees ) ) ) );

		PhysicsComponent* physics = entity.GetComponent<PhysicsComponent>();
		physics->SetFriction( 0.0f );
		physics->SetRestitution( 1.0f );
		entity.GetActor()->SetLinearVelocity( makeVector() );
		entity.GetActor()->SetAngularVelocity( makeVector() );
	}
}

void DriftingScene::UpdateRoom()
{
	// Note: The centers stay inside the room, and the box is around the whole bodies
	constexpr float kLargestBody = 0.8f;
	constexpr float kAlpha       = 0.25f;
	debugDraw::DrawAxisAlignedBox( AxisAlignedBox( Vec3::V_Zero, Vec3::V_One * Scalar( kRoom + kLargestBody ) ), Color::V_White.WithAlpha( kAlpha ) );

	for( Entity* entity : m_Entities )
	{
		PhysicsActor& actor = *entity->GetActor();
		if( actor.GetBodyType() == BodyType::Static )
			continue;

		const Vec3 center   = actor.GetCentroid();
		Vec3       velocity = actor.GetLinearVelocity();
		for( int axis = 0; axis < 3; ++axis )
		{
			if( fabsf( center[axis] ) > kRoom && center[axis] * velocity[axis] > 0.0f )
			{
				velocity[axis] = -velocity[axis];
			}
		}
		actor.SetLinearVelocity( velocity );
	}
}
