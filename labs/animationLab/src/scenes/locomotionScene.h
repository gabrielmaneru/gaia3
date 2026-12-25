#pragma once

#include "animationScene.h"

#include <core/math/vector.h>

#include <vector>

class BlendPlayer;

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
	// Note: One humanoid, with the strip of floor under it and how deep its feet were in the last moments
	struct Walker
	{
		AnimationComponent* animation = nullptr;
		float               x         = 0.0f;
		float               distance  = 0.0f;
		float               depth     = 0.0f;
		float               depthAge  = 0.0f;
	};

	// Note: A corner of the mesh of a foot, in the space of the bone that moves it
	struct FootPoint
	{
		u32  bone = 0;
		Vec3 position;
	};

	void AddWalker( float x, float speed );
	void FindFootPoints();
	void PlaySpace();
	void SetLineSpeeds();

	const BlendPlayer& GetPlayer( const Walker& walker ) const;

	// Note: How far under the floor the lowest foot is
	float GetFootDepth( const Walker& walker ) const;
	void  MoveWalker( Walker& walker, float frameTime ) const;
	void  DrawTitle( const Walker& walker ) const;

	BlendSpace MakeSpace() const;

	// Note: How much of the pose comes from each clip, and where the step is
	void DrawMix() const;
	void DrawPhase() const;

	float m_Speed         = 0.0f;
	bool  m_bChangesSpeed = true;
	bool  m_bInStep       = true;

	// Note: Of the last one in the line
	float m_FastestSpeed = 5.0f;

	float m_Time = 0.0f;

	// Note: How long the poses of all of them took, in ms. Only measured while the details are shown
	float m_PoseTime = 0.0f;

	// Note: One, or the whole line
	std::vector<Walker>    m_Walkers;
	std::vector<FootPoint> m_FootPoints;
};
