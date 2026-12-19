#include "entityScene.h"

#include <core/app.h>
#include <physics/collider/collider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>
#include <scene/level.h>

#include <imgui.h>

void EntityScene::Clear()
{
	for( const Entity* entity : m_Entities )
	{
		App::GetSession().GetCurrentLevel()->RemoveEntity( entity->GetId() );
	}
	m_Entities.clear();

	// Note: So the same scene always goes the same way
	GetWorld().Reset();
}

Entity& EntityScene::Keep( Entity& entity )
{
	m_Entities.push_back( &entity );
	return entity;
}

void EntityScene::Remove( Entity& entity )
{
	std::erase( m_Entities, &entity );
	App::GetSession().GetCurrentLevel()->RemoveEntity( entity.GetId() );
}

PhysicsWorld& EntityScene::GetWorld() const
{
	return App::GetSession().GetCurrentLevel()->GetPhysicsWorld();
}

void EntityScene::PushAt( const Ray& ray, float impulse )
{
	constexpr float kReach = 1000.0f;

	QueryHit hit;
	if( GetWorld().Raycast( ray, kReach, hit ) && hit.collider->GetBody() != nullptr )
	{
		hit.collider->GetBody()->ApplyImpulseAt( ray.direction * Scalar( impulse ), hit.point );
	}
}

void EntityScene::DrawPauseSettings()
{
	Session& session = App::GetSession();
	bool     bPaused = session.GetPlayState() == PlayState::Paused;
	if( ImGui::Checkbox( "Paused", &bPaused ) )
	{
		if( bPaused )
		{
			session.Pause();
		}
		else
		{
			session.Play();
		}
	}
	ImGui::SameLine();
	ImGui::BeginDisabled( !bPaused );
	if( ImGui::Button( "Step" ) )
	{
		session.Step();
	}
	ImGui::SetItemTooltip( "Goes on for a sixtieth of a second" );
	ImGui::EndDisabled();
}
