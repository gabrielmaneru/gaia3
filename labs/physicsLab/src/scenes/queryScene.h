#pragma once

#include "entityScene.h"

#include <core/physics/collider/collider.h>
#include <core/physics/physicsActor.h>
#include <core/physics/physicsWorld.h>
#include <core/system/types.h>

#include <vector>

// Asks the world of shapes going around a mesh what a ray or a shape touches
class QueryScene : public EntityScene
{
public:
	QueryScene();

	const char* GetName() const override { return "Queries and detection"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	enum class Query : u8
	{
		Raycast,
		Overlap,
		Detect,
		Count
	};

	void Build() override;
	void Clear() override;
	void AddShapes();
	void RunQuery();

	// Note: Only there while it is the chosen query, and another one when its type or size changes
	void UpdateZone();

	// Note: The shape that asks, and where
	unique<Collider> MakeCollider() const;
	RigidTransform   GetStart() const;
	bool             IsTouched( const Entity& entity ) const;

	u32          m_Start = 0;
	u32          m_End   = 0;
	Query        m_Query = Query::Raycast;
	ColliderType m_Type  = ColliderType::Box;

	// Note: Detects everything. Not an entity's, as it asks like the shape of an overlap does
	PhysicsActor* m_Zone      = nullptr;
	Vec3          m_ZoneScale = Vec3::V_One;

	// Note: How many times one has started and stopped touching the zone
	int m_StartedCount = 0;
	int m_EndedCount   = 0;

	// Note: The last update's results. The hit is the nearest one, and only of a ray
	bool                             m_bHit = false;
	QueryHit                         m_Hit;
	std::vector<const PhysicsActor*> m_Touched;

	// Note: Of the last query, in milliseconds
	float m_QueryTime = 0.0f;
};
