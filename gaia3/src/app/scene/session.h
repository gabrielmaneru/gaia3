#pragma once

#include <app/scene/level.h>
#include <core/system/resourceManager.h>
#include <core/system/types.h>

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

	bool OpenLevel( std::string_view levelName );

	// Note: Starts the game. The level is kept as it is now, for Editor_Stop to go back to
	bool Play();
	void Pause();

	// Note: Physics steps per second for every level, for any frame rate
	void SetPhysicsRate( u32 stepsPerSecond );

	static constexpr float kStepTime = 1.0f / 60.0f;

	PlayState GetPlayState() const { return m_PlayState; }

	Level*           GetCurrentLevel() { return m_CurrentLevel.get(); }
	ResourceManager& GetResourceManager() { return m_ResourceManager; }

	void Editor_NewLevel();
	bool Editor_SaveCurrentLevel();
	bool Editor_SaveCurrentLevelAs( std::string_view fileName );

	// Note: Goes back to the level as it was before Play, except for the entities with a camera, which belong to the editor
	bool Editor_Stop();

	// Note: While the game is paused, the next Update advances it by kStepTime, with the physics steps that fit in that time
	void Editor_Step();

private:
	void Editor_KeepCameras( LevelSnapshot& snapshot );
	bool Editor_CanSave() const;

	// Note: When the game is playing or paused, Editor_Stop goes back to this level
	void SetCurrentLevel( const shared<Level>& level );

	ResourceManager m_ResourceManager;
	shared<Level>   m_CurrentLevel = nullptr;
	u32             m_PhysicsRate  = PhysicsWorld::kDefaultStepRate;

	PlayState m_PlayState = PlayState::Stopped;

	bool          m_Editor_bStepRequested = false;
	LevelSnapshot m_Editor_PlayedSnapshot;
};
