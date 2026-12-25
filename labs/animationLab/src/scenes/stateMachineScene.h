#pragma once

#include "animationScene.h"

#include <string>
#include <vector>

class AnimStateMachinePlayer;

// A humanoid whose state machine chooses the clips, from its speed, its jumps and whether it is on the ground
class StateMachineScene : public AnimationScene
{
public:
	StateMachineScene();

	const char* GetName() const override { return "State machine"; }

	void Update() override;
	void DrawWindow() override;
	void DrawDetails() override;

private:
	void Build() override;
	void Clear() override;

	void MoveHumanoid( float frameTime );
	void MoveFloor( float frameTime );

	// Note: How fast the lowest corner of the feet moves over the floor
	void MeasureSlide( float frameTime );

	// Note: At the bottom of the view, with the arrow of the last transition
	void DrawStates() const;

	const AnimStateMachinePlayer& GetPlayer() const;

	bool  m_bByItself = true;
	float m_Speed     = 0.0f;
	bool  m_bJumps    = false;

	float m_Time    = 0.0f;
	float m_Height  = 0.0f;
	float m_UpSpeed = 0.0f;

	// Note: In the air the clips don't move over the floor, so it goes on as it was
	float m_FloorSpeed    = 0.0f;
	float m_FloorDistance = 0.0f;
	bool  m_bKeepsSpeed   = false;

	std::string m_State;
	std::string m_LastState;

	// Note: Where the corners were in the last frame, and the slides of the last seconds in cm/s
	std::vector<FootPoint> m_FootPoints;
	std::vector<Vec3>      m_FootPlaces;
	std::vector<float>     m_Slides;

	// Note: Since the last one that was added
	float m_SlideDistance = 0.0f;
	float m_SlideTime     = 0.0f;

	AnimationComponent* m_Animation = nullptr;
};
