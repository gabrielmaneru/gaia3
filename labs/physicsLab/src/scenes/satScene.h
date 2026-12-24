#pragma once

#include "labScene.h"
#include "satPairs.h"

#include <core/physics/contacts/contactManifold.h>
#include <core/physics/contacts/satContacts.h>
#include <core/physics/shapes/polytope.h>

#include <vector>

// Pairs of boxes that come together in each of the ways that boxes can touch. The details have the axes that the separating axis theorem tests
// for one of the pairs, and the contact from the best axis
class SatScene : public LabScene
{
public:
	SatScene();

	const char* GetName() const override { return "Separating axes (SAT)"; }

	void Update() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	struct Axis
	{
		AxisSource source = AxisSource::FirstFace;

		// Note: The index of the face, or of the edge direction of each box, like in LeastOverlap
		u32 firstIndex  = 0;
		u32 secondIndex = 0;

		// Note: The direction along the axis with the smallest overlap. The overlap is negative when there is a gap
		Vec3  normal  = Vec3::V_Up;
		float overlap = 0.0f;

		// Note: The two edges are parallel, so their cross product isn't an axis
		bool bParallel = false;
	};

	OrientedBox MakeBox( u32 handle ) const;

	// Note: Its contact points and its name, or its gap while the boxes are apart
	void DrawPair( u32 pair ) const;

	// Note: In the order that the engine tests them. Each one has both directions of its axis
	void FindAxes( const Polytope& first, const Polytope& second );
	void AddAxis( const Polytope& first, const Polytope& second, const Axis& axis, const Axis& opposite );

	// Note: The axis that the engine chooses: the first with a gap, or the one with the smallest overlap
	void FindAnswer( const Polytope& first, const Polytope& second );

	// Note: Draws the part of the axis that each box covers, above the boxes
	void DrawProjection( const Polytope& first, const Polytope& second, const Axis& axis ) const;
	void DrawSource( const Polytope& first, const Polytope& second, const Axis& axis ) const;
	void DrawCut( const Polytope& first, const Polytope& second, const Axis& axis ) const;

	std::vector<SatPair> m_Pairs;

	// Note: The pair in the details, and the axis of it that is drawn
	u32  m_Pair          = 0;
	u32  m_Selected      = 0;
	bool m_bFollowAnswer = true;
	bool m_bShowContact  = true;

	// Note: The results of the last update, for the window
	std::vector<Axis> m_Axes;
	u32               m_Answer = 0;
	bool              m_bApart = false;
	ContactManifold   m_Manifold;
};
