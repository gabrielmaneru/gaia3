#pragma once

#include "animationScene.h"

#include <string>
#include <vector>

// Two humanoids that change between the same clips at the same time, one with a fade and the other without it
class CrossfadeScene : public AnimationScene
{
public:
	CrossfadeScene();

	const char* GetName() const override { return "Crossfade"; }

	void Update() override;
	void DrawWindow() override;
	void DrawDetails() override;

private:
	// Note: How much of the first humanoid's pose came from each clip, at some moment
	struct Sample
	{
		float time      = 0.0f;
		float shares[2] = {};
	};

	void Build() override;
	void Clear() override;

	void ChangeClips();
	void RememberShares();
	void DrawGraph() const;

	std::string m_Clips[2]    = { "walk", "idle" };
	float       m_FadeSeconds = 0.3f;

	// Note: The one of m_Clips that plays now
	u32 m_Clip = 0;

	// Note: In the Interrupted setup, the seconds until it goes back to the first clip. 0 when it isn't waiting for that
	float m_BackIn = 0.0f;

	float               m_Time = 0.0f;
	std::vector<Sample> m_Samples;

	AnimationComponent* m_WithFade    = nullptr;
	AnimationComponent* m_WithoutFade = nullptr;
};
