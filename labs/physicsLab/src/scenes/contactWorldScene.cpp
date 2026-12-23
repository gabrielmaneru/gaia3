#include "contactWorldScene.h"

#include "labEntities.h"

#include <app/components/physicsComponent.h>
#include <app/scene/entity.h>
#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/physics/physicsWorld.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <algorithm>
#include <math.h>
#include <random>
#include <vector>

namespace
{
// Note: The room the bodies start and stay in, from its center
constexpr float kRoom = 4.0f;
} // namespace

const char* ContactWorldScene::GetDescription() const
{
	return "Bodies drifting around a static mesh. Every step the world finds the pairs whose boxes overlap through its "
	       "trees, then the contacts of those that really touch, drawn in orange. They "
	       "bounce without losing speed, so they keep drifting.";
}

void ContactWorldScene::Build()
{
	constexpr float kMeshSize = 2.66f;

	Clear();
	GetWorld().SetGravity( Vec3::V_Zero );
	Keep( AddLabMesh( "suzanne", kMeshSize, RigidTransform() ) );

	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	auto                                  makeVector = [&]() { return Vec3( unit( random ), unit( random ), unit( random ) ); };

	constexpr ColliderType kTypes[] = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule };
	for( int i = 0; i < m_Count; ++i )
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

void ContactWorldScene::KeepInside()
{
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

void ContactWorldScene::Update()
{
	KeepInside();

	std::vector<const RigidBody*> touching;
	for( const Contact& contact : GetWorld().GetContacts() )
	{
		contact.manifold.Transformed( contact.first->GetActor()->GetInterpolatedBodyPose( contact.first->GetIndex() ) ).Editor_DebugDraw();
		if( contact.manifold.IsTouching() )
		{
			touching.push_back( contact.first );
			touching.push_back( contact.second );
		}
	}

	// Note: Something always touches the mesh, so it stays gray
	for( Entity* entity : m_Entities )
	{
		const Collider& collider = entity->GetActor()->GetCollider();
		DrawLabEntity( *entity, IsWireframe(), collider.GetType() != ColliderType::Mesh && Contains( touching, &entity->GetActor()->GetBody() ) );
	}

	if( m_bShowPairs )
	{
		for( const ActorPair& pair : GetWorld().GetPairs() )
		{
			debugDraw::DrawLine( pair.first->GetPose().position, pair.second->GetPose().position, Color::V_Green, false );
		}
	}
}

void ContactWorldScene::DrawWindow()
{
	if( ImGui::SliderInt( "Bodies", &m_Count, 2, 400 ) )
	{
		Build();
	}
	DrawPauseSettings();
	ImGui::Checkbox( "Show pairs", &m_bShowPairs );

	const std::vector<Contact>& contacts      = GetWorld().GetContacts();
	const u64                   touchingCount = std::count_if( contacts.begin(), contacts.end(), []( const Contact& contact ) { return contact.manifold.IsTouching(); } );
	ImGui::Text( "%llu pairs near, %llu contacts, %llu touching", GetWorld().GetPairs().size(), contacts.size(), touchingCount );
	ImGui::Text( "Step %.3f ms", GetWorld().Editor_GetStepCost() );
}
