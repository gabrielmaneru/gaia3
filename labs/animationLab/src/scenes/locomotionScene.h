#pragma once

#include "animationScene.h"

#include <vector>

struct BlendSpace;

// Humanoids whose speed chooses between standing, walking, jogging and running
class LocomotionScene : public AnimationScene
{
public:
	LocomotionScene();

	const char* GetName() const override { return "Locomotion"; }

	void Update() override;
	void DrawWindow() override;
	void DrawDetails() override;

private:
	void Build() override;
	void Clear() override;
	void BuildCrowd();

	BlendSpace MakeSpace() const;

	// Note: How much of the pose comes from each clip, and where the step is
	void DrawMix() const;
	void DrawPhase() const;

	float m_Speed         = 0.0f;
	bool  m_bChangesSpeed = true;
	bool  m_bInStep       = true;

	float m_Time     = 0.0f;
	float m_Distance = 0.0f;

	// Note: How long the poses of all of them took, in ms. Only measured while the details are shown
	float m_PoseTime = 0.0f;

	// Note: In the Crowd setup there are many, and otherwise one
	std::vector<AnimationComponent*> m_Animations;
};
