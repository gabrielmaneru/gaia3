#pragma once

#include <core/math/rigidTransform.h>
#include <core/math/vector.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/system/types.h>

#include <vector>

class Collider;

// A point of the first collider minus a point of the second. All of these points make the Minkowski difference of the two colliders, and
// the origin is inside it when they overlap
struct DifferencePoint
{
	Vec3 position = Vec3::V_Zero;
	Vec3 onFirst  = Vec3::V_Zero;
	Vec3 onSecond = Vec3::V_Zero;

	// Note: The farthest point of the difference along direction
	static DifferencePoint GetFarthest( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Vec3& direction );

	bool IsSamePair( const DifferencePoint& other ) const { return onFirst == other.onFirst && onSecond == other.onSecond; }
};

// A point, a segment, a triangle or a tetrahedron inside the Minkowski difference
struct Simplex
{
	static constexpr u32 kMaxPoints = 4;

	DifferencePoint points[kMaxPoints];

	// Note: The weight of each point in the simplex's closest point to the origin. They add up to 1
	float weights[kMaxPoints] = {};
	u32   count               = 0;

	Vec3 GetNearest() const;
};

// The Gilbert-Johnson-Keerthi algorithm: finds how far apart two convex colliders are, and their closest points. Each step adds the farthest
// point of the difference toward the origin to its simplex. It only uses support points, so round shapes count as their middle. The
// colliders have to outlive it
class Gjk
{
public:
	Gjk( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose );

	// Note: Stops early once the colliders are known to be farther apart than maxDistance
	void Run( float maxDistance );

	// Note: Returns false once it can't get closer
	bool Step();

	// Note: Only known after the last step
	bool IsOverlapping() const { return m_bOverlapping; }

	// Note: The colliders are at least this far apart
	float GetLeastDistance() const { return m_LeastDistance; }

	const Simplex& GetSimplex() const { return m_Simplex; }

	// Note: One point on each collider. They are the same when the colliders overlap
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

// The shortest way to separate two overlapping colliders
struct Penetration
{
	// Note: Moving the second collider along the normal by depth separates them
	Vec3  normal = Vec3::V_Up;
	float depth  = 0.0f;

	// Note: The deepest point of each collider inside the other
	Vec3 onFirst  = Vec3::V_Zero;
	Vec3 onSecond = Vec3::V_Zero;
};

// The expanding polytope algorithm: finds the shortest way to separate two overlapping colliders. It grows a polytope inside their Minkowski
// difference until its nearest face to the origin is on the surface, and that face has the normal and the depth. One of the colliders
// needs volume, and both have to outlive it
class Epa
{
public:
	// Note: The points go counterclockwise seen from outside
	struct Face
	{
		u32   points[3] = {};
		Vec3  normal    = Vec3::V_Up;
		float distance  = 0.0f;
		bool  bRemoved  = false;
	};

	// Note: Starts from GJK's last simplex, completed to 4 points
	Epa( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, const Simplex& simplex );

	void Run();

	// Note: Grows past the nearest face. Returns false when the difference has nothing past it
	bool Step();

	const std::vector<DifferencePoint>& GetPoints() const { return m_Points; }
	const std::vector<Face>&            GetFaces() const { return m_Faces; }
	const Face&                         GetNearestFace() const;
	Penetration                         GetPenetration() const;

private:
	// Note: Adds the farthest points it finds until there is a tetrahedron
	void CompleteSimplex();

	// Note: Removes that face and the ones connected to it that the new point is in front of
	void RemoveFrom( u64 index, const DifferencePoint& added );

	// Note: Replaces the nearest face and those around it with faces to the new point
	void Expand( const DifferencePoint& added );
	void AddFace( u32 a, u32 b, u32 c );

	const Collider&              m_First;
	RigidTransform               m_FirstPose;
	const Collider&              m_Second;
	RigidTransform               m_SecondPose;
	std::vector<DifferencePoint> m_Points;
	std::vector<Face>            m_Faces;

	// Note: The faces before the last step, in case rounding breaks it
	std::vector<Face> m_PreviousFaces;

	// Note: How far from its face rounding can leave a point
	float m_Tolerance = 0.0f;
};

// Note: Where two convex colliders touch, from GJK, or from EPA when their middles overlap. One of them needs volume without its
// radius. Returns false when they are farther apart than the margin
bool GetContact_ConvexConvex( const Collider& first, const RigidTransform& firstPose, const Collider& second, const RigidTransform& secondPose, ContactManifold& outManifold, float margin = 0.0f );
