#pragma once

#include "entityScene.h"

class AnimationComponent;

// A scene with humanoids that play clips in place, over a floor that can move under them
class AnimationScene : public EntityScene
{
public:
	// Note: Nothing here has a collider, which is what the wireframe shows
	bool HasModels() const override { return false; }
	bool HasDetails() const override { return true; }

protected:
	static constexpr float kFloorSize = 20.0f;

	void                AddFloor();
	AnimationComponent* AddHumanoid( const char* name, const Vec3& position );

	// Note: Lines across the floor every so many meters, moved back by distance
	static void DrawFloorLines( float spacing, float distance );
};
