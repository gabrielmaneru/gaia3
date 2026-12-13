#include "session.h"

#include <components/cameraComponent.h>
#include <core/log.h>
#include <core/time.h>

#include <algorithm>

bool Session::Init( std::string_view startLevel, std::string_view commonPath, std::string_view appPath, const std::vector<std::string>& extraPaths )
{
	if( !m_ResourceManager.Init( commonPath, appPath, extraPaths ) )
		return false;

	m_PlayState      = PlayState::Stopped;
	m_bStepRequested = false;

	// Note: An empty start level means starting from a new level
	if( startLevel.empty() )
	{
		m_CurrentLevel = new_shared<Level>();
	}
	else if( shared<Level> levelResource = m_ResourceManager.FindResource<Level>( startLevel, true ) )
	{
		m_CurrentLevel = levelResource;
	}
	else
	{
		GAIA_WARN( "Session: start level {} is not available, using a new level", startLevel );
		m_CurrentLevel = new_shared<Level>();
	}
	m_CurrentLevel->GetPhysicsWorld().SetStepRate( m_PhysicsRate );

	return true;
}

void Session::Update()
{
	const float frameTime = Time::GetFrameTime();
	m_CurrentLevel->Update( UpdateGroup::Always, frameTime );

	if( m_PlayState == PlayState::Playing )
	{
		m_CurrentLevel->Update( UpdateGroup::Game, frameTime );
	}
	else if( m_bStepRequested )
	{
		m_CurrentLevel->Update( UpdateGroup::Game, kStepTime );
	}
	m_bStepRequested = false;
}

bool Session::Play()
{
	if( m_PlayState == PlayState::Stopped && !m_CurrentLevel->TakeSnapshot( m_PlayedSnapshot ) )
	{
		GAIA_ERROR( "Session: failed to keep level {}, not playing it", m_CurrentLevel->GetName() );
		return false;
	}

	m_PlayState      = PlayState::Playing;
	m_bStepRequested = false;
	return true;
}

void Session::Pause()
{
	if( m_PlayState == PlayState::Playing )
	{
		m_PlayState = PlayState::Paused;
	}
}

bool Session::Stop()
{
	if( m_PlayState == PlayState::Stopped )
		return true;

	m_PlayState      = PlayState::Stopped;
	m_bStepRequested = false;
	KeepCameras( m_PlayedSnapshot );
	return m_CurrentLevel->RestoreSnapshot( m_PlayedSnapshot );
}

void Session::SetPhysicsRate( u32 stepsPerSecond )
{
	m_PhysicsRate = stepsPerSecond;
	if( m_CurrentLevel != nullptr )
	{
		m_CurrentLevel->GetPhysicsWorld().SetStepRate( m_PhysicsRate );
	}
}

void Session::Step()
{
	m_bStepRequested = m_PlayState == PlayState::Paused;
}

void Session::KeepCameras( LevelSnapshot& snapshot )
{
	LevelSnapshot current;
	if( !m_CurrentLevel->TakeSnapshot( current ) )
		return;

	for( size_t i = 0; i < current.entityIds.size(); ++i )
	{
		const u64  id = current.entityIds[i];
		const auto it = std::find( snapshot.entityIds.begin(), snapshot.entityIds.end(), id );
		if( it == snapshot.entityIds.end() || m_CurrentLevel->FindEntity( id )->GetComponent<CameraComponent>() == nullptr )
			continue;

		const auto index                        = static_cast<Json::ArrayIndex>( it - snapshot.entityIds.begin() );
		snapshot.levelJson["m_Entities"][index] = current.levelJson["m_Entities"][static_cast<Json::ArrayIndex>( i )];
	}
}

void Session::SetCurrentLevel( const shared<Level>& level )
{
	m_CurrentLevel = level;
	m_CurrentLevel->GetPhysicsWorld().SetStepRate( m_PhysicsRate );
	if( m_PlayState != PlayState::Stopped && !m_CurrentLevel->TakeSnapshot( m_PlayedSnapshot ) )
	{
		GAIA_ERROR( "Session: failed to keep level {}, stopping the game", m_CurrentLevel->GetName() );
		m_PlayState = PlayState::Stopped;
	}
}

bool Session::CanSave() const
{
	if( m_PlayState == PlayState::Stopped )
		return true;

	GAIA_ERROR( "Session: stop the game before saving, the level has changed while playing" );
	return false;
}

void Session::Shutdown()
{
	m_PlayState = PlayState::Stopped;
	m_CurrentLevel.reset();
	m_ResourceManager.Shutdown();
}

void Session::NewLevel()
{
	if( m_CurrentLevel != nullptr )
	{
		m_CurrentLevel->Unload();
	}

	SetCurrentLevel( new_shared<Level>() );
}

bool Session::OpenLevel( std::string_view levelName )
{
	// Note: The new level loads first, so a failed load keeps the current level running
	shared<Level> level = m_ResourceManager.FindResource<Level>( levelName, true );
	if( level == nullptr )
	{
		GAIA_ERROR( "Session: failed to open level {}", levelName );
		return false;
	}

	if( level == m_CurrentLevel )
		return true;

	// Note: A level loaded from disk stays in the ResourceManager, so unloading is what removes it from the scene
	if( m_CurrentLevel != nullptr )
	{
		m_CurrentLevel->Unload();
	}

	SetCurrentLevel( level );
	return true;
}

bool Session::SaveCurrentLevel()
{
	if( !CanSave() )
		return false;

	if( m_CurrentLevel == nullptr || m_CurrentLevel->IsNew() )
	{
		GAIA_ERROR( "Session: the current level has no file yet, save it with a name first" );
		return false;
	}

	const std::string path( m_CurrentLevel->GetPath() );
	return m_CurrentLevel->SaveAs( path );
}

bool Session::SaveCurrentLevelAs( std::string_view fileName )
{
	if( m_CurrentLevel == nullptr || !CanSave() )
		return false;

	return m_ResourceManager.SaveResourceAs<Level>( m_CurrentLevel, fileName );
}
