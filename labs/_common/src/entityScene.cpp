#include "entityScene.h"

#include <app/app.h>
#include <app/scene/level.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsWorld.h>
#include <core/physics/rigidBody.h>
#include <core/system/time.h>

#include <imgui.h>

void EntityScene::Clear()
{
	for( const Entity* entity : m_Entities )
	{
		App::GetSession().GetCurrentLevel()->RemoveEntity( entity->GetId() );
	}
	m_Entities.clear();
	m_WaitedTime = 0.0f;

	// Note: Starts the physics again, so the same scene always moves in the same way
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

bool EntityScene::IsPaused() const
{
	return App::GetSession().GetPlayState() == PlayState::Paused;
}

float EntityScene::GetFrameTime() const
{
	if( IsPaused() )
		return m_bSteps ? Session::kStepTime : 0.0f;

	return Time::GetFrameTime();
}

bool EntityScene::HasPassed( float seconds )
{
	m_WaitedTime += GetFrameTime();
	if( m_WaitedTime < seconds )
		return false;

	m_WaitedTime -= seconds;
	return true;
}

void EntityScene::PushAt( const Ray& ray, float impulse )
{
	constexpr float kReach = 1000.0f;

	QueryHit hit;
	if( GetWorld().Raycast( ray, kReach, hit ) )
	{
		hit.actor->ApplyBodyImpulseAt( hit.actor->GetBodyOfShape( hit.shape ).GetIndex(), ray.direction * Scalar( impulse ), hit.point );
	}
}

void EntityScene::DrawPauseSettings()
{
	Session& session = App::GetSession();
	bool     bPaused = IsPaused();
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
	m_bSteps = ImGui::Button( "Step" );
	if( m_bSteps )
	{
		session.Editor_Step();
	}
	ImGui::SetItemTooltip( "Goes on for a sixtieth of a second" );
	ImGui::EndDisabled();
}

void EntityScene::DrawSleepSettings( bool& bShowIslands )
{
	bool bCanSleep = GetWorld().CanSleep();
	if( ImGui::Checkbox( "Sleeping", &bCanSleep ) )
	{
		GetWorld().SetCanSleep( bCanSleep );
	}
	ImGui::SetItemTooltip( "Bodies at rest aren't simulated until something wakes them. Those asleep are darker" );
	ImGui::SameLine();
	ImGui::Checkbox( "Show islands", &bShowIslands );
	ImGui::SetItemTooltip( "Bodies that touch or are joined, in gray when asleep" );
	u64 movable = 0;
	for( const RigidBody* body : GetWorld().GetBodies() )
	{
		movable += body->GetType() != BodyType::Static ? 1 : 0;
	}
	ImGui::Text( "%llu of %llu bodies asleep, %llu islands", GetWorld().Editor_GetAsleepCount(), movable, GetWorld().GetIslands().size() );
}
