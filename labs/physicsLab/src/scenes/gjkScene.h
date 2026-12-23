#pragma once

#include "labScene.h"

#include <core/physics/collider/collider.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/physics/contacts/gjkEpaContacts.h>
#include <core/physics/shapes/shapeFace.h>

#include <vector>

// Two shapes and their Minkowski difference, with the steps GJK and EPA take around the origin in it, and what each one rests on
// where they touch
class GjkScene : public LabScene
{
public:
	GjkScene();

	const char* GetName() const override { return "Minkowski (GJK and EPA)"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	// What each algorithm had after a step
	struct Step
	{
		// Note: The points of GJK's simplex, or the faces of EPA's polytope
		u32   count    = 0;
		float distance = 0.0f;
		bool  bEpa     = false;
	};

	struct Side
	{
		u32              handle = 0;
		int              choice = 0;
		unique<Collider> collider;
		RigidTransform   pose;

		// Note: Along the contact's normal, out to its surface. None when they are apart
		ShapeFace restingPoints;
	};

	// Note: A box, a sphere, a capsule, a cylinder or one of the models' hulls, where its handle is
	void UpdateCollider( Side& side );

	void FindRestingPoints( Side& side, const Vec3& normal ) const;

	void Run( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose );
	void DrawDifference( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose ) const;

	Side m_First;
	Side m_Second;
	u32  m_Selected           = 0;
	bool m_bFollowEnd         = true;
	bool m_bShowRestingPoints = true;
	bool m_bShowContacts      = true;

	// Note: The last update's results, for the window
	std::vector<Step>            m_Steps;
	std::vector<ContactManifold> m_Manifolds;
	Penetration                  m_Penetration;
	float                        m_Radius     = 0.0f;
	float                        m_Distance   = 0.0f;
	bool                         m_bPenetrate = false;
};
