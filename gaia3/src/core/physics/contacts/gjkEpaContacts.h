#pragma once

#include <core/math/rigidTransform.h>
#include <core/math/vector.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/system/types.h>

#include <vector>

class Collider;

// A point of one collider minus one of another. Those of every pair of points make their Minkowski difference, and the origin is
// inside it when the two overlap
struct DifferencePoint
{
	Vec3 position = Vec3::V_Zero;
	Vec3 onFirst  = Vec3::V_Zero;
	Vec3 onSecond = Vec3::V_Zero;

	// Note: The difference's farthest along the direction
	static DifferencePoint GetFarthest( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Vec3& direction );

	bool IsSamePair( const DifferencePoint& other ) const { return onFirst == other.onFirst && onSecond == other.onSecond; }
};

// A point, a segment, a triangle or a tetrahedron inside the Minkowski difference
struct Simplex
{
	static constexpr u32 kMaxPoints = 4;

	DifferencePoint points[kMaxPoints];

	// Note: How much of each point makes the simplex's nearest to the origin, all adding up to 1
	float weights[kMaxPoints] = {};
	u32   count               = 0;

	Vec3 GetNearest() const;
};

// The Gilbert-Johnson-Keerthi algorithm: how far apart two convex colliders are, and where. Its simplex moves to the origin, each
// step with the farthest point of the difference toward it. It only knows their support points, so a round one counts as its middle,
// and the colliders have to outlive it
class Gjk
{
public:
	Gjk( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose );

	// Note: Steps until the end, or until they are known to be more than this far apart
	void Run( float maxDistance );

	// Note: False when there is nothing nearer
	bool Step();

	// Note: Not until its last step
	bool IsOverlapping() const { return m_bOverlapping; }

	// Note: How far apart they are at least, as far as it knows
	float GetLeastDistance() const { return m_LeastDistance; }

	const Simplex& GetSimplex() const { return m_Simplex; }

	// Note: One on each collider, the same when they overlap
	void GetClosestPoints( Vec3& outOnFirst, Vec3& outOnSecond ) const;

private:
	const Collider& m_First;
	RigidTransform  m_FirstPose;
	const Collider& m_Second;
	RigidTransform  m_SecondPose;
	Simplex         m_Simplex;
	float           m_LeastDistance = 0.0f;
	bool            m_bOverlapping  = false;
};

// The shortest way to part two colliders that overlap
struct Penetration
{
	// Note: Moving the second along it by the depth parts them
	Vec3  normal = Vec3::V_Up;
	float depth  = 0.0f;

	// Note: The deepest point of each inside the other
	Vec3 onFirst  = Vec3::V_Zero;
	Vec3 onSecond = Vec3::V_Zero;
};

// The expanding polytope algorithm: it grows inside the Minkowski difference of two colliders that overlap until it reaches the
// difference's nearest face to the origin, whose normal and distance part them. One of the two needs some volume, and the colliders
// have to outlive it
class Epa
{
public:
	// Note: Its corners turn counterclockwise seen from outside
	struct Face
	{
		u32   points[3] = {};
		Vec3  normal    = Vec3::V_Up;
		float distance  = 0.0f;
		bool  bRemoved  = false;
	};

	// Note: From GJK's last simplex, adding points to the ones with less than 4
	Epa( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Simplex& simplex );

	void Run();

	// Note: Grows past its nearest face, false when the difference ends there
	bool Step();

	const std::vector<DifferencePoint>& GetPoints() const { return m_Points; }
	const std::vector<Face>&            GetFaces() const { return m_Faces; }
	const Face&                         GetNearestFace() const;
	Penetration                         GetPenetration() const;

private:
	// Note: Adds the farthest points from the ones it has, until they are a tetrahedron
	void CompleteSimplex();

	// Note: That face, and those the new point is in front of from side to side
	void RemoveFrom( u64 index, const DifferencePoint& added );

	// Note: The new point takes the place of the nearest face and of those around it
	void Expand( const DifferencePoint& added );
	void AddFace( u32 a, u32 b, u32 c );

	const Collider&              m_First;
	RigidTransform               m_FirstPose;
	const Collider&              m_Second;
	RigidTransform               m_SecondPose;
	std::vector<DifferencePoint> m_Points;
	std::vector<Face>            m_Faces;

	// Note: From before the last step, in case rounding breaks it
	std::vector<Face> m_PreviousFaces;

	// Note: How far rounding can have a point from its face
	float m_Tolerance = 0.0f;
};

// Note: Where two convex colliders touch, by GJK, and by EPA when their middles overlap. One of the two needs some volume without its
// radius. False when they are farther apart than the margin
bool GetContact_ConvexConvex( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, ContactManifold& outManifold, float margin = 0.0f );
