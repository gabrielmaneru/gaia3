#pragma once

#include "labScene.h"

#include <vector>

class Entity;
class PhysicsWorld;

// A scene that creates entities in its level when it opens, so they can be seen with their models
class EntityScene : public LabScene
{
public:
	void Open() override { Build(); }
	void Close() override { Clear(); }
	bool HasModels() const override { return true; }
	void StartAgain() override { Build(); }

protected:
	// Note: Has to call Clear first, to remove the last entities
	virtual void Build() = 0;
	virtual void Clear();

	// Note: Adds the entity to the list, so Clear removes it
	Entity& Keep( Entity& entity );
	void    Remove( Entity& entity );

	// Note: The PhysicsWorld of the level
	PhysicsWorld& GetWorld() const;

	bool IsPaused() const;

	// Note: The time that this frame moves the level, 0 while paused except when it is stepped
	float GetFrameTime() const;

	// Note: True once every so many seconds, not counting the time paused. Call it once a frame. Clear starts it again
	bool HasPassed( float seconds );

	// Note: Pushes the body that the ray hits, at that point
	void PushAt( const Ray& ray, float impulse );

	// Note: Draws the buttons that pause the session and step it while it is paused
	void DrawPauseSettings();

	// Note: Draws whether bodies can sleep, how many are asleep, and a checkbox to show the islands
	void DrawSleepSettings( bool& bShowIslands );

	// Note: In the order they were added
	std::vector<Entity*> m_Entities;

private:
	// Note: Since HasPassed was last true
	float m_WaitedTime = 0.0f;

	// Note: The Step button was pressed in the last frame, and the level does it in this one
	bool m_bSteps = false;
};
