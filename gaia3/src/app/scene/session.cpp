#include "session.h"

#include <app/components/cameraComponent.h>
#include <core/system/log.h>
#include <core/system/time.h>
#include <core/utils/containers.h>

bool Session::Init( std::string_view startLevel, std::string_view commonPath, std::string_view appPath, const std::vector<std::string>& extraPaths )
{
	if( !m_ResourceManager.Init( commonPath, appPath, extraPaths ) )
		return false;

	m_PlayState             = PlayState::Stopped;
	m_Editor_bStepRequested = false;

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
	if( GetPlayState() == PlayState::Playing )
	{
		m_CurrentLevel->Update( Time::GetFrameTime() );
	}
	else if( m_Editor_bStepRequested )
	{
		m_CurrentLevel->Update( kStepTime );
	}
	else
	{
		m_CurrentLevel->Editor_Update( Time::GetFrameTime() );
	}
	m_Editor_bStepRequested = false;
}

bool Session::Play()
{
	if( GetPlayState() == PlayState::Stopped && !m_CurrentLevel->TakeSnapshot( m_Editor_PlayedSnapshot ) )
	{
		GAIA_ERROR( "Session: failed to keep level {}, not playing it", m_CurrentLevel->GetName() );
		return false;
	}

	m_PlayState             = PlayState::Playing;
	m_Editor_bStepRequested = false;
	return true;
}

void Session::Pause()
{
	if( GetPlayState() == PlayState::Playing )
	{
		m_PlayState = PlayState::Paused;
	}
}

void Session::SetPhysicsRate( u32 stepsPerSecond )
{
	m_PhysicsRate = stepsPerSecond;
	if( m_CurrentLevel != nullptr )
	{
		m_CurrentLevel->GetPhysicsWorld().SetStepRate( m_PhysicsRate );
	}
}

void Session::Editor_NewLevel()
{
	if( m_CurrentLevel != nullptr )
	{
		m_CurrentLevel->Unload();
	}

	SetCurrentLevel( new_shared<Level>() );
}

bool Session::Editor_SaveCurrentLevel()
{
	if( !Editor_CanSave() )
		return false;

	if( m_CurrentLevel == nullptr || m_CurrentLevel->IsNew() )
	{
		GAIA_ERROR( "Session: the current level has no file yet, save it with a name first" );
		return false;
	}

	const std::string path( m_CurrentLevel->GetPath() );
	return m_CurrentLevel->Editor_SaveAs( path );
}

bool Session::Editor_SaveCurrentLevelAs( std::string_view fileName )
{
	if( m_CurrentLevel == nullptr || !Editor_CanSave() )
		return false;

	return m_ResourceManager.Editor_SaveResourceAs<Level>( m_CurrentLevel, fileName );
}

bool Session::Editor_Stop()
{
	if( GetPlayState() == PlayState::Stopped )
		return true;

	m_PlayState             = PlayState::Stopped;
	m_Editor_bStepRequested = false;
	Editor_KeepCameras( m_Editor_PlayedSnapshot );
	return m_CurrentLevel->RestoreSnapshot( m_Editor_PlayedSnapshot );
}

void Session::Editor_Step()
{
	m_Editor_bStepRequested = GetPlayState() == PlayState::Paused;
}

void Session::Editor_KeepCameras( LevelSnapshot& snapshot )
{
	LevelSnapshot current;
	if( !m_CurrentLevel->TakeSnapshot( current ) )
		return;

	for( size_t i = 0; i < current.entityIds.size(); ++i )
	{
		const u64 id    = current.entityIds[i];
		const int index = IndexOf( snapshot.entityIds, id );
		if( index < 0 || m_CurrentLevel->FindEntity( id )->GetComponent<CameraComponent>() == nullptr )
			continue;

		snapshot.levelJson["m_Entities"][index] = current.levelJson["m_Entities"][static_cast<Json::ArrayIndex>( i )];
	}
}

bool Session::Editor_CanSave() const
{
	if( GetPlayState() == PlayState::Stopped )
		return true;

	GAIA_ERROR( "Session: stop the game before saving, the level has changed while playing" );
	return false;
}

void Session::SetCurrentLevel( const shared<Level>& level )
{
	m_CurrentLevel = level;
	m_CurrentLevel->GetPhysicsWorld().SetStepRate( m_PhysicsRate );
	if( GetPlayState() != PlayState::Stopped && !m_CurrentLevel->TakeSnapshot( m_Editor_PlayedSnapshot ) )
	{
		GAIA_ERROR( "Session: failed to keep level {}, stopping the game", m_CurrentLevel->GetName() );
		m_PlayState = PlayState::Stopped;
	}
}

void Session::Shutdown()
{
	m_PlayState = PlayState::Stopped;
	m_CurrentLevel.reset();
	m_ResourceManager.Shutdown();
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
