#pragma once

#include "labScene.h"

#include <core/types.h>
#include <physics/collider/collider.h>
#include <physics/physicsWorld.h>
#include <physics/rigidBody.h>

#include <vector>

// Asks a PhysicsWorld of shapes going around a mesh what a ray or a shape touches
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
		Overlap,
		Detect,
		Count
	};

	// Which pieces of the compound a ray or a shape looks for
	enum class Pieces : u8
	{
		All,
		Simple,
		Detailed,
		Count
	};

	struct Object
	{
		RigidBody        body;
		unique<Collider> collider;
	};

	// Counts what it is told
	class CollisionCounter : public ColliderListener
	{
	public:
		void OnCollisionStarted( Collider& other ) override { ++startedCount; }
		void OnCollisionEnded( Collider& other ) override { ++endedCount; }

		int startedCount = 0;
		int endedCount   = 0;
	};

	void AddObjects();
	void RunQuery();

	// Note: The dragon's hull and a box around it, with a type each
	void AddCompound();
	void DrawCompound() const;

	// Note: The others always count
	QueryFilter MakeFilter() const;

	// Note: Only there while it is the chosen query, and another one when its type or size changes
	void UpdateZone();

	// Note: The shape that asks, where Start is
	unique<Collider> MakeCollider() const;
	RigidTransform   GetStart() const;
	bool             IsTouched( const Collider& collider ) const;

	u32          m_Start   = 0;
	u32          m_End     = 0;
	Query        m_Query   = Query::Raycast;
	ColliderType m_Type    = ColliderType::Box;
	Pieces       m_Pieces  = Pieces::All;
	bool         m_bPaused = false;

	PhysicsWorld                m_World;
	std::vector<unique<Object>> m_Objects;

	// Note: Never moves, like the mesh
	unique<Collider> m_Compound;

	// Note: Detects everything
	unique<Collider> m_Zone;
	CollisionCounter m_ZoneCounter;
	Vec3             m_ZoneScale = Vec3::V_One;

	// Note: The last update's results. The hit is the nearest one, and only of a ray
	bool                         m_bHit = false;
	QueryHit                     m_Hit;
	std::vector<const Collider*> m_Touched;

	// Note: Of the last query, in milliseconds
	float m_QueryTime = 0.0f;
};
