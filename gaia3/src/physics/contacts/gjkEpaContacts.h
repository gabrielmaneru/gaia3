#pragma once

#include <core/types.h>
#include <math/vector.h>
#include <physics/contacts/contactManifold.h>
#include <physics/shapes/convexSolid.h>

#include <vector>

// A corner of one solid minus one of another. Those of every pair of corners hold their Minkowski difference, every point of the
// first minus every point of the second, and the origin is inside it when the two overlap
struct DifferencePoint
{
	Vec3 position = Vec3::V_Zero;
	u32  first    = 0;
	u32  second   = 0;

	static DifferencePoint Make( const ConvexCorners& first, const ConvexCorners& second, u32 firstCorner, u32 secondCorner );

	// Note: The difference's farthest along the direction
	static DifferencePoint GetFarthest( const ConvexCorners& first, const ConvexCorners& second, const Vec3& direction );

	bool IsSamePair( const DifferencePoint& other ) const { return first == other.first && second == other.second; }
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

// The Gilbert-Johnson-Keerthi algorithm: how far apart two convex solids are, and where. Its simplex moves to the origin, each
// step with the farthest point of the difference toward it
class Gjk
{
public:
	Gjk( const ConvexCorners& first, const ConvexCorners& second );

	// Note: Steps until the end, or until they are known to be more than this far apart
	void Run( float maxDistance );

	// Note: False when there is nothing nearer
	bool Step();

	// Note: Not until its last step
	bool IsOverlapping() const { return m_bOverlapping; }

	// Note: How far apart they are at least, as far as it knows
	float GetLeastDistance() const { return m_LeastDistance; }

	const Simplex& GetSimplex() const { return m_Simplex; }

	// Note: One on each solid, the same when they overlap
	void GetClosestPoints( Vec3& outOnFirst, Vec3& outOnSecond ) const;

private:
	ConvexCorners m_First;
	ConvexCorners m_Second;
	Simplex       m_Simplex;
	float         m_LeastDistance = 0.0f;
	bool          m_bOverlapping  = false;
};

// The shortest way to part two solids that overlap
struct Penetration
{
	// Note: Moving the second along it by the depth parts them
	Vec3  normal = Vec3::V_Up;
	float depth  = 0.0f;

	// Note: The deepest point of each inside the other
	Vec3 onFirst  = Vec3::V_Zero;
	Vec3 onSecond = Vec3::V_Zero;
};

// The expanding polytope algorithm: it grows inside the Minkowski difference of two solids that overlap until it reaches the
// difference's nearest face to the origin, whose normal and distance part them. One of the two needs some volume
class Epa
{
public:
	// Note: Its corners turn counterclockwise seen from outside
	struct Face
	{
		u32   points[3] = {};
		Vec3  normal    = Vec3::V_Up;
		float distance  = 0.0f;
	};

	// Note: From GJK's last simplex, adding points to the ones with less than 4
	Epa( const ConvexCorners& first, const ConvexCorners& second, const Simplex& simplex );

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

	// Note: The new point takes the place of every face it is in front of
	void Expand( const DifferencePoint& added );
	void AddFace( u32 a, u32 b, u32 c );

	ConvexCorners                m_First;
	ConvexCorners                m_Second;
	std::vector<DifferencePoint> m_Points;
	std::vector<Face>            m_Faces;

	// Note: How far rounding can have a point from its face
	float m_Tolerance = 0.0f;
};

// Note: Where two convex shapes touch, by GJK, and by EPA when their middles overlap. It only needs their corners, so it works for
// hulls. One of the two needs some volume without its radius. False when they are apart
bool GetContact_ConvexConvex( const ConvexSolid& first, const ConvexSolid& second, ContactManifold& outManifold );
