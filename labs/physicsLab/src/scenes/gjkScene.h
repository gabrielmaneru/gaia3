#pragma once

#include "labScene.h"

#include <core/physics/collider/collider.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/physics/contacts/gjkEpaContacts.h>
#include <core/physics/shapes/shapeFace.h>

#include <vector>

// Two shapes and their Minkowski difference, with the steps that GJK and EPA take in it. When the shapes touch, it also shows the face that
// each one rests on
class GjkScene : public LabScene
{
public:
	GjkScene();

	const char* GetName() const override { return "Minkowski (GJK and EPA)"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	// What an algorithm had after a step
	struct Step
	{
		// Note: The number of points in the simplex of GJK, or of faces in the polytope of EPA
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

		// Note: The face along the normal of the contact, on the surface of the shape. Empty when the shapes are apart
		ShapeFace restingPoints;
	};

	// Note: Makes the box, sphere, capsule, cylinder or model hull, at its handle
	void UpdateCollider( Side& side );

	void FindRestingPoints( Side& side, const Vec3& normal ) const;

	// Note: Finds the steps of both algorithms, and in the details draws the selected one
	void Run( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose );
	// Note: What the last step found: how far apart the shapes are, or how deep they overlap
	void DrawResult( const Gjk& gjk ) const;
	void DrawDifference( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose ) const;

	Side m_First;
	Side m_Second;
	u32  m_Selected           = 0;
	bool m_bFollowEnd         = true;
	bool m_bShowRestingPoints = true;
	bool m_bShowContacts      = true;

	// Note: The results of the last update, for the window
	std::vector<Step>            m_Steps;
	std::vector<ContactManifold> m_Manifolds;
	Penetration                  m_Penetration;
	float                        m_Radius     = 0.0f;
	float                        m_Distance   = 0.0f;
	bool                         m_bPenetrate = false;
};
