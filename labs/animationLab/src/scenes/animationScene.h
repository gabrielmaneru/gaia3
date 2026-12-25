#pragma once

#include "entityScene.h"

#include <core/animation/blendSpace.h>
#include <core/math/vector.h>
#include <core/utils/color.h>

#include <vector>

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

	// Note: A corner of the mesh of a foot, in the space of the bone that moves it
	struct FootPoint
	{
		u32  bone = 0;
		Vec3 position;
	};

	void                AddFloor();
	AnimationComponent* AddHumanoid( const char* name, const Vec3& position );

	// Note: The clips of standing, walking, jogging and running, mixed by the speed of the floor
	static BlendSpace MakeSpeedSpace();

	// Note: The ones of the humanoid's two feet
	static std::vector<FootPoint> FindFootPoints();

	// Note: The bones of a humanoid at the origin, white without colors. The one under the mouse is orange and has its name next to it
	static void DrawBones( const Entity& humanoid, const std::vector<Color>& colors = {} );

	// Note: The one nearest to the ray, or BoneData::kNoParent when it goes far from all of them
	static u32 FindBone( const Entity& humanoid, const Ray& ray );

	// Note: Lines across the floor every so many meters, moved back by distance. With a strip they are only there
	static void DrawFloorLines( float spacing, float distance );
	static void DrawFloorStrip( float x, float width, float length, float spacing, float distance );
};

// Note: For the draw lists of ImGui
u32 PackColor( const Color& color );
