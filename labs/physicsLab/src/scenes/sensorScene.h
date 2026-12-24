#pragma once

#include "driftingScene.h"

#include <core/physics/physicsWorld.h>
#include <core/system/types.h>

#include <deque>
#include <vector>

// The three ways to ask the world what is around: rays that turn like a scanner, a zone that detects what goes in, and a shape that finds
// what is inside it
class SensorScene : public DriftingScene
{
public:
	SensorScene();

	const char* GetName() const override { return "Sensors"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;

private:
	// Note: Where a ray of the scanner hit
	struct ScanPoint
	{
		RayHit hit;

		// Note: In degrees, counting every turn since the start
		float angle = 0.0f;
	};

	void Build() override;
	void Clear() override;

	void UpdateScanner();
	void UpdateZone();
	void UpdateSphere();

	// Note: The ray of the details, between its two handles
	void UpdateRay();

	int m_Count = 32;

	// Note: How far the scanner has turned, in degrees
	float                 m_Angle = 0.0f;
	std::deque<ScanPoint> m_Points;

	// Note: It isn't an entity, as nothing collides with it
	PhysicsActor*                    m_Zone = nullptr;
	std::vector<const PhysicsActor*> m_InZone;
	int                              m_EnteredCount = 0;
	int                              m_LeftCount    = 0;

	std::vector<const PhysicsActor*> m_InSphere;

	u32      m_Start = 0;
	u32      m_End   = 0;
	bool     m_bHit  = false;
	QueryHit m_Hit;

	// Note: The time that each query of the last update took, in milliseconds
	float m_ScanTime   = 0.0f;
	float m_SphereTime = 0.0f;
	float m_RayTime    = 0.0f;
	int   m_RayCount   = 0;
};
