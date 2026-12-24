#pragma once

#include "entityScene.h"

// Bodies that drift around a room without gravity. They bounce without losing speed, so they never stop
class DriftingScene : public EntityScene
{
protected:
	// Note: Also turns the gravity off
	void AddDrifting( int count );

	// Note: The room has no walls, so the bodies that leave it are turned around. Its limits are drawn as a faint box
	void UpdateRoom();
};
