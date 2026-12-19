#pragma once

#include "labScene.h"

#include <vector>

class Entity;
class PhysicsWorld;

// A scene that fills its level with entities when it opens, so it can be seen with their models
class EntityScene : public LabScene
{
public:
	void Open() override { Build(); }
	void Close() override { Clear(); }
	bool HasModels() const override { return true; }

protected:
	// Note: Starts by clearing what there is
	virtual void Build() = 0;
	virtual void Clear();

	// Note: So Clear removes it
	Entity& Keep( Entity& entity );
	void    Remove( Entity& entity );

	// Note: The level's
	PhysicsWorld& GetWorld() const;

	// Note: Pushes the body under the ray, if any, where it hits
	void PushAt( const Ray& ray, float impulse );

	// Note: Pauses the session, and steps it while paused
	void DrawPauseSettings();

	// Note: Whether bodies can sleep and how many do, and a checkbox to see their islands
	void DrawSleepSettings( bool& bShowIslands );

	// Note: In the order they were added
	std::vector<Entity*> m_Entities;
};
