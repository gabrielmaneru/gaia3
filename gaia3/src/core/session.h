#pragma once

#include <core/types.h>
#include <scene/level.h>
#include <system/resourceManager.h>

#include <string_view>

// Whether the game advances
enum class PlayState
{
	Stopped,
	Playing,
	Paused
};

class Session
{
public:
	bool Init( std::string_view startLevel, std::string_view commonPath, std::string_view appPath, const std::vector<std::string>& extraPaths = {} );
	void Update();
	void Shutdown();

	void NewLevel();
	bool OpenLevel( std::string_view levelName );
	bool SaveCurrentLevel();
	bool SaveCurrentLevelAs( std::string_view fileName );

	// Note: Play keeps the level as it is, and Stop goes back to it. Only the entities with a camera stay as they are, as
	// the camera is the editor's
	bool Play();
	void Pause();
	bool Stop();

	// Note: Steps per second of every level's physics, whatever the frame rate
	void SetPhysicsRate( u32 stepsPerSecond );

	// Note: While paused, the next Update advances the game by kStepTime, as many physics steps as fit in it
	void Step();

	static constexpr float kStepTime = 1.0f / 60.0f;

	PlayState GetPlayState() const { return m_PlayState; }

	Level*           GetCurrentLevel() { return m_CurrentLevel.get(); }
	ResourceManager& GetResourceManager() { return m_ResourceManager; }

private:
	void KeepCameras( LevelSnapshot& snapshot );
	bool CanSave() const;

	// Note: Makes the level the one Stop goes back to when the game isn't stopped
	void SetCurrentLevel( const shared<Level>& level );

	ResourceManager m_ResourceManager;
	shared<Level>   m_CurrentLevel = nullptr;
	u32             m_PhysicsRate  = PhysicsWorld::kDefaultStepRate;

	PlayState     m_PlayState      = PlayState::Stopped;
	bool          m_bStepRequested = false;
	LevelSnapshot m_PlayedSnapshot;
};
