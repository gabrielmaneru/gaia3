#pragma once

#include "labScene.h"

#include <core/physics/contacts/contactManifold.h>
#include <core/physics/contacts/satContacts.h>
#include <core/physics/shapes/polytope.h>

#include <vector>

// Two boxes, every direction the separating axis theorem tests between them, and the contact the best one gives
class SatScene : public LabScene
{
public:
	SatScene();

	const char* GetName() const override { return "Separating axes (SAT)"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	struct Axis
	{
		AxisSource source = AxisSource::FirstFace;

		// Note: The face's number, or the direction of each one's edge, as in LeastOverlap
		u32 firstIndex  = 0;
		u32 secondIndex = 0;

		// Note: The way along it that overlaps the least, negative for a gap
		Vec3  normal  = Vec3::V_Up;
		float overlap = 0.0f;

		// Note: Two edges with no direction across them
		bool bParallel = false;
	};

	OrientedBox MakeBox( u32 handle ) const;

	// Note: In the order the engine tests them, with both ways along each in one
	void FindAxes( const Polytope& first, const Polytope& second );
	void AddAxis( const Polytope& first, const Polytope& second, const Axis& axis, const Axis& opposite );

	// Note: The axis the engine ends on, the first with a gap or the one that overlaps the least
	void FindAnswer( const Polytope& first, const Polytope& second );

	// Note: Both shapes flattened onto the axis, above them
	void DrawProjection( const Polytope& first, const Polytope& second, const Axis& axis ) const;
	void DrawSource( const Polytope& first, const Polytope& second, const Axis& axis ) const;
	void DrawCut( const Polytope& first, const Polytope& second, const Axis& axis ) const;

	u32  m_First         = 0;
	u32  m_Second        = 0;
	u32  m_Selected      = 0;
	bool m_bFollowAnswer = true;
	bool m_bShowContact  = true;

	// Note: The last update's results, for the window
	std::vector<Axis> m_Axes;
	u32               m_Answer = 0;
	bool              m_bApart = false;
	ContactManifold   m_Manifold;
};
