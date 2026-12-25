#pragma once

#include "animationScene.h"

#include <string>

// A humanoid that waves over any speed, from the bone that is chosen
class LayersScene : public AnimationScene
{
public:
	LayersScene();

	const char* GetName() const override { return "Layers"; }

	void Update() override;
	void DrawWindow() override;
	void DrawDetails() override;

	// Note: Waves from the bone under the click
	void OnClicked( const Ray& ray ) override;

private:
	void Build() override;
	void Clear() override;

	void Wave();
	void SetBone( const std::string& bone );

	float       m_Speed       = 1.4f;
	bool        m_bWaves      = true;
	std::string m_Bone        = "UpperArm.R";
	float       m_FadeSeconds = 0.25f;

	// Note: The seconds until the next wave, and how far the floor has moved
	float m_NextWave = 0.0f;
	float m_Distance = 0.0f;

	AnimationComponent* m_Animation = nullptr;
};
