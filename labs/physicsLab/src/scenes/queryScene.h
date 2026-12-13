#pragma once

#include "labScene.h"

#include <core/types.h>
#include <physics/collider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <vector>

// Asks a PhysicsWorld of shapes going around a mesh what a ray, a moving shape or a still one touches
class QueryScene : public LabScene
{
public:
	QueryScene();
	~QueryScene() override;

	const char* GetName() const override { return "Queries and detection"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	enum class Query : u8
	{
		Raycast,
		ShapeCast,
		Overlap,
		Detect,
		Count
	};

	struct Object
	{
		RigidBody body;
		Collider  collider;
	};

	// Detects everything, and counts what it is told
	class Zone : public Collider
	{
	public:
		int startedCount = 0;
		int endedCount   = 0;

	private:
		void OnCollisionStarted( Collider& other ) override { ++startedCount; }
		void OnCollisionEnded( Collider& other ) override { ++endedCount; }
	};

	void AddObjects();
	void RunQuery();

	// Note: Only in the world while it is the chosen query
	void UpdateZone();

	RigidTransform GetStart() const;
	ColliderShape  MakeShape() const;
	bool           IsTouched( const Collider& collider ) const;

	u32          m_Start   = 0;
	u32          m_End     = 0;
	Query        m_Query   = Query::ShapeCast;
	ColliderType m_Type    = ColliderType::Box;
	bool         m_bPaused = false;

	PhysicsWorld                m_World;
	std::vector<unique<Object>> m_Objects;
	Zone                        m_Zone;
	bool                        m_bZoneAdded = false;

	// Note: The last update's results. The hit is the nearest one, and only of a cast
	bool                         m_bHit = false;
	QueryHit                     m_Hit;
	std::vector<const Collider*> m_Touched;

	// Note: Of the last query, in milliseconds
	float m_QueryTime = 0.0f;
};
