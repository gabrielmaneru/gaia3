#pragma once

#include "labScene.h"

#include <physics/contacts/contactManifold.h>
#include <physics/contacts/gjkEpaContacts.h>
#include <physics/shapes/colliderShape.h>

#include <vector>

// Two shapes and their Minkowski difference, with the steps GJK and EPA take around the origin in it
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
		u32           handle = 0;
		int           choice = 0;
		ColliderShape shape;
	};

	// Note: A box, a sphere, a capsule or one of the models' hulls
	static ColliderShape MakeShape( int choice, const Vec3& scale );
	RigidTransform       GetPose( const Side& side ) const;

	void Run( const ConvexSolid& first, const ConvexSolid& second );
	void DrawDifference( const ConvexSolid& first, const ConvexSolid& second ) const;
	void DrawGjk( const Gjk& gjk, const ConvexSolid& first, const ConvexSolid& second ) const;
	void DrawEpa( const Epa& epa, const ConvexSolid& first, const ConvexSolid& second ) const;
	void DrawPoint( const DifferencePoint& point, const ConvexSolid& first, const ConvexSolid& second ) const;

	Side m_First;
	Side m_Second;
	u32  m_Selected      = 0;
	bool m_bFollowEnd    = true;
	bool m_bShowContacts = true;

	// Note: The last update's results, for the window
	std::vector<Step>            m_Steps;
	std::vector<ContactManifold> m_Manifolds;
	Penetration                  m_Penetration;
	float                        m_Radius     = 0.0f;
	float                        m_Distance   = 0.0f;
	bool                         m_bPenetrate = false;
};
