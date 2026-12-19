#include "contactWorldScene.h"

#include "labColliders.h"
#include "labEntities.h"

#include <components/colliderComponent.h>
#include <components/rigidBodyComponent.h>
#include <core/containers.h>
#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <physics/physicsWorld.h>
#include <scene/entity.h>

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

		RigidBody& body = entity.GetComponent<RigidBodyComponent>()->GetBody();
		body.SetLinearVelocity( makeVector() );
		body.SetAngularVelocity( makeVector() );

		ColliderComponent* collider = entity.GetComponent<ColliderComponent>();
		collider->SetFriction( 0.0f );
		collider->SetRestitution( 1.0f );
	}
}

void ContactWorldScene::KeepInside()
{
	for( Entity* entity : m_Entities )
	{
		RigidBodyComponent* component = entity->GetComponent<RigidBodyComponent>();
		if( component == nullptr )
			continue;

		RigidBody& body     = component->GetBody();
		const Vec3 center   = body.GetCentroid();
		Vec3       velocity = body.GetLinearVelocity();
		for( int axis = 0; axis < 3; ++axis )
		{
			if( fabsf( center[axis] ) > kRoom && center[axis] * velocity[axis] > 0.0f )
			{
				velocity[axis] = -velocity[axis];
			}
		}
		body.SetLinearVelocity( velocity );
	}
}

void ContactWorldScene::Update()
{
	KeepInside();

	std::vector<const Collider*> touching;
	for( const Contact& contact : GetWorld().GetContacts() )
	{
		DrawLabContacts( contact.manifold );
		if( contact.manifold.IsTouching() )
		{
			touching.push_back( contact.first );
			touching.push_back( contact.second );
		}
	}

	// Note: Something always touches the mesh, so it stays gray
	for( Entity* entity : m_Entities )
	{
		const ColliderComponent* collider = entity->GetComponent<ColliderComponent>();
		DrawLabEntity( *entity, GetView(), collider->GetType() != ColliderType::Mesh && Contains( touching, &collider->GetCollider() ) );
	}

	if( m_bShowPairs )
	{
		for( const ColliderPair& pair : GetWorld().GetPairs() )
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
	ImGui::Text( "Step %.3f ms", GetWorld().GetStepCost() );
}
