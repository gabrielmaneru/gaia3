#pragma once

#include "animationScene.h"

#include <string>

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
	void Build() override;
	void Clear() override;

	void DrawFloor() const;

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
