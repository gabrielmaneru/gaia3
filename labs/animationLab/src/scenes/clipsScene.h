#pragma once

#include "animationScene.h"

#include <core/math/shapes/segment.h>
#include <core/system/types.h>

#include <string>
#include <vector>

class Model;

// The engine's humanoid playing its clips, over a floor that moves back at the speed of the clip
class ClipsScene : public AnimationScene
{
public:
	ClipsScene();

	const char* GetName() const override { return "Clips"; }

	void Update() override;
	void DrawWindow() override;
	void DrawDetails() override;

private:
	// Note: A bone goes to each of its children, so it can have several
	struct BoneShape
	{
		u32     bone = 0;
		Segment segment;
	};

	void Build() override;
	void Clear() override;

	void DrawFloor() const;

	// Note: Draws the bones, with the one under the mouse in another color and its name next to it
	void                   DrawBones() const;
	std::vector<BoneShape> GetBoneShapes() const;

	// Note: Null when the humanoid's file doesn't exist
	const Model* GetModel() const;

	// Note: 0 without a clip
	double GetClipLength() const;

	std::string m_Clip  = "walk";
	bool        m_bLoop = true;
	float       m_Speed = 1.0f;

	Entity*             m_Humanoid  = nullptr;
	AnimationComponent* m_Animation = nullptr;
};
