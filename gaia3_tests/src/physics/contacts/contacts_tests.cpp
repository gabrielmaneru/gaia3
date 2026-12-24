#include "testContacts.h"

#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/geometry/intersection.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/contacts/surfaceContacts.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cfloat>
#include <math.h>
#include <random>
#include <set>
#include <vector>

namespace
{
constexpr float kTolerance = 2e-4f;

void ExpectNear( const Vec3& value, const Vec3& expected, float tolerance = kTolerance )
{
	EXPECT_NEAR( value.x, expected.x, tolerance );
	EXPECT_NEAR( value.y, expected.y, tolerance );
	EXPECT_NEAR( value.z, expected.z, tolerance );
}

// Note: The points can be in any order
void ExpectPoints( const ContactManifold& manifold, const std::vector<Vec3>& positions, float depth )
{
	ASSERT_EQ( manifold.pointCount, positions.size() );
	for( const Vec3& position : positions )
	{
		const bool bFound = std::any_of( manifold.points, manifold.points + manifold.pointCount, [&]( const ContactPoint& point ) { return IsClose( point.position, position, kTolerance ); } );
		EXPECT_TRUE( bFound ) << position.x << " " << position.y << " " << position.z;
	}
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		EXPECT_NEAR( manifold.points[i].depth, depth, kTolerance );
	}
}

OrientedBox MakeBox( const Vec3& center, const Vec3& halfSize, const Vec3& degrees = Vec3::V_Zero )
{
	return OrientedBox( center, GetMatrix33FromQuat( GetQuatFromEuler( degrees ) ), halfSize );
}

Capsule MakeCapsule( const Vec3& center, const Vec3& halfSegment, float radius )
{
	return Capsule( Segment( center - halfSegment, center + halfSegment ), radius );
}

struct ColliderAndPose
{
	unique<Collider> collider;
	RigidTransform   pose;
};

ColliderAndPose MakeCollider( const Sphere& sphere )
{
	return { new_unique<SphereCollider>( sphere.radius ), RigidTransform( sphere.center, Quat::V_Identity ) };
}

ColliderAndPose MakeCollider( const OrientedBox& box )
{
	return { new_unique<BoxCollider>( box.halfSize ), RigidTransform( box.center, GetQuatFromMatrix33( box.axes ) ) };
}

ColliderAndPose MakeCollider( const Capsule& capsule )
{
	// Note: A capsule collider goes along Y
	const Vec3 up = Normalize( capsule.segment.b - capsule.segment.a );
	Vec3       x;
	Vec3       z;
	GetPerpendicularAxes( up, x, z );
	const RigidTransform pose( capsule.segment.GetPoint( 0.5f ), GetQuatFromMatrix33( Matrix33( x, up, Cross( x, up ) ) ) );
	return { new_unique<CapsuleCollider>( capsule.radius, capsule.segment.GetLength() * 0.5f ), pose };
}

// Note: Two solid shapes only have one manifold
template <typename First, typename Second>
bool GetContact( const First& first, const Second& second, ContactManifold& outManifold )
{
	std::vector<ContactManifold> manifolds;
	const ColliderAndPose        a = MakeCollider( first );
	const ColliderAndPose        b = MakeCollider( second );
	AddWorldContacts( *a.collider, a.pose, *b.collider, b.pose, manifolds );
	EXPECT_LE( manifolds.size(), 1u );
	outManifold = manifolds.empty() ? ContactManifold() : manifolds[0];
	return !manifolds.empty();
}

// Note: Random shapes near the origin, so most of them touch and some don't
class RandomShapes
{
public:
	Vec3 MakePosition() { return Vec3( m_Unit( m_Random ), m_Unit( m_Random ), m_Unit( m_Random ) ) * Scalar( 1.2f ); }

	float MakeSize() { return 0.45f + 0.35f * m_Unit( m_Random ); }

	Quat MakeRotation() { return GetQuatFromEuler( Vec3( m_Unit( m_Random ), m_Unit( m_Random ), m_Unit( m_Random ) ) * Scalar( 180.0f ) ); }

	Sphere  MakeSphere() { return Sphere( MakePosition(), MakeSize() ); }
	Capsule MakeCapsule()
	{
		const float halfHeight = MakeSize();
		return ::MakeCapsule( MakePosition(), MakeRotation().Rotate( Vec3( 0.0f, halfHeight, 0.0f ) ), MakeSize() * 0.6f );
	}
	OrientedBox MakeBox()
	{
		const Vec3 halfSize( MakeSize(), MakeSize(), MakeSize() );
		return OrientedBox( MakePosition(), GetMatrix33FromQuat( MakeRotation() ), halfSize );
	}

private:
	std::mt19937                          m_Random = std::mt19937( 11 );
	std::uniform_real_distribution<float> m_Unit   = std::uniform_real_distribution<float>( -1.0f, 1.0f );
};

Sphere Move( const Sphere& sphere, const Vec3& offset )
{
	return Sphere( sphere.center + offset, sphere.radius );
}

Capsule Move( const Capsule& capsule, const Vec3& offset )
{
	return Capsule( Segment( capsule.segment.a + offset, capsule.segment.b + offset ), capsule.radius );
}

OrientedBox Move( const OrientedBox& box, const Vec3& offset )
{
	return OrientedBox( box.center + offset, box.axes, box.halfSize );
}

bool HoldsPoint( const Sphere& shape, const Vec3& point, float tolerance )
{
	return point.Distance( GetClosestPoint( shape, point ) ) < tolerance;
}

bool HoldsPoint( const Capsule& shape, const Vec3& point, float tolerance )
{
	return point.Distance( GetClosestPoint( shape, point ) ) < tolerance;
}

bool HoldsPoint( const OrientedBox& shape, const Vec3& point, float tolerance )
{
	return point.Distance( GetClosestPoint( shape, point ) ) < tolerance;
}

// Note: From each point, half of the depth along the normal reaches each surface. The tolerance is for triangles that share a normal
bool IsOnBoth( const ContactManifold& manifold, const OrientedBox& first, const OrientedBox& second )
{
	const float sameNormalSin = sqrtf( 1.0f - ContactManifold::kSameNormalCos * ContactManifold::kSameNormalCos );
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		const ContactPoint& point     = manifold.points[i];
		const Vec3          halfDepth = manifold.normal * Scalar( point.depth * 0.5f );
		const float         tolerance = 1e-3f + fabsf( point.depth ) * 0.5f * sameNormalSin;
		if( !HoldsPoint( first, point.position + halfDepth, tolerance ) || !HoldsPoint( second, point.position - halfDepth, tolerance ) )
			return false;
	}
	return true;
}

// Note: There has to be a contact exactly when the shapes intersect. Its points are inside both, and moving along the normal parts them
template <typename MakeFirstFn, typename MakeSecondFn>
void TestRandomPairs( MakeFirstFn&& makeFirstFn, MakeSecondFn&& makeSecondFn )
{
	u32 touching = 0;
	u32 apart    = 0;
	for( u32 i = 0; i < 2000; ++i )
	{
		const auto first  = makeFirstFn();
		const auto second = makeSecondFn();

		ContactManifold manifold;
		const bool      bTouching = GetContact( first, second, manifold );
		ASSERT_EQ( bTouching, Intersects( first, second ) ) << "pair " << i;
		if( !bTouching )
		{
			++apart;
			continue;
		}

		++touching;
		ASSERT_GE( manifold.pointCount, 1u ) << "pair " << i;
		ASSERT_LE( manifold.pointCount, ContactManifold::kMaxPoints );
		ASSERT_NEAR( manifold.normal.Length(), 1.0f, 1e-3f ) << "pair " << i;

		std::set<ContactFeature> features;
		for( u32 j = 0; j < manifold.pointCount; ++j )
		{
			const ContactPoint& point = manifold.points[j];
			features.insert( point.feature );
			EXPECT_GE( point.depth, -1e-3f ) << "pair " << i;

			// Note: The point is in the middle of the overlap, so it can only be out of a shape by half of the depth
			EXPECT_TRUE( HoldsPoint( first, point.position, point.depth * 0.5f + 1e-2f ) ) << "pair " << i;
			EXPECT_TRUE( HoldsPoint( second, point.position, point.depth * 0.5f + 1e-2f ) ) << "pair " << i;
		}
		EXPECT_EQ( features.size(), manifold.pointCount ) << "pair " << i;

		// Note: Clipped points can be less deep than the whole overlap, so it can take more than one push
		auto moved = second;
		for( u32 push = 0; push < 50; ++push )
		{
			ContactManifold left;
			if( !GetContact( first, moved, left ) )
				break;
			moved = Move( moved, left.normal * Scalar( left.GetDepth() + 1e-3f ) );
		}
		EXPECT_FALSE( Intersects( first, moved ) ) << "pair " << i;
	}
	EXPECT_GT( touching, 200u );
	EXPECT_GT( apart, 200u );
}

// Note: A flat floor that faces up, of size by size squares of one unit, with two triangles each
CollisionMesh MakeFloor( int size )
{
	std::vector<Vec3> positions;
	std::vector<u32>  indices;
	const float       half = 0.5f * static_cast<float>( size );
	for( int z = 0; z < size; ++z )
	{
		for( int x = 0; x < size; ++x )
		{
			const u32   first = static_cast<u32>( positions.size() );
			const float left  = static_cast<float>( x ) - half;
			const float back  = static_cast<float>( z ) - half;
			positions.insert( positions.end(), { Vec3( left, 0.0f, back ), Vec3( left, 0.0f, back + 1.0f ), Vec3( left + 1.0f, 0.0f, back + 1.0f ), Vec3( left + 1.0f, 0.0f, back ) } );
			indices.insert( indices.end(), { first, first + 1, first + 2, first, first + 2, first + 3 } );
		}
	}
	return CollisionMesh( positions, indices );
}

// Note: Two squares of 4 units that share the edge at x 0. The second one is turned up by those degrees
CollisionMesh MakeFold( float degrees )
{
	const float             x         = 4.0f * cosf( ToRadians( degrees ) );
	const float             y         = 4.0f * sinf( ToRadians( degrees ) );
	const std::vector<Vec3> positions = { Vec3( -4.0f, 0.0f, -2.0f ), Vec3( -4.0f, 0.0f, 2.0f ), Vec3( 0.0f, 0.0f, 2.0f ), Vec3( 0.0f, 0.0f, -2.0f ), Vec3( x, y, 2.0f ), Vec3( x, y, -2.0f ) };
	return CollisionMesh( positions, { 0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 4, 5 } );
}

template <typename Shape>
void AddSurfaceContacts( const Shape& shape, const CollisionMesh& mesh, std::vector<ContactManifold>& outManifolds )
{
	const ColliderAndPose made = MakeCollider( shape );
	AddSurfaceContacts( *made.collider, made.pose, MeshCollider( new_shared<CollisionMesh>( mesh ) ), outManifolds );
}
} // namespace

TEST( ContactsTests, SpheresTouchBetweenTheirCenters )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( Sphere( Vec3::V_Zero, 1.0f ), Sphere( Vec3( 1.5f, 0.0f, 0.0f ), 1.0f ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Right );
	ExpectPoints( manifold, { Vec3( 0.75f, 0.0f, 0.0f ) }, 0.5f );

	EXPECT_FALSE( GetContact( Sphere( Vec3::V_Zero, 1.0f ), Sphere( Vec3( 2.1f, 0.0f, 0.0f ), 1.0f ), manifold ) );
	EXPECT_EQ( manifold.pointCount, 0u );
}

TEST( ContactsTests, SpheresWithTheSameCenterStillHaveANormal )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( Sphere( Vec3::V_One, 1.0f ), Sphere( Vec3::V_One, 0.5f ), manifold ) );
	EXPECT_NEAR( manifold.normal.Length(), 1.0f, kTolerance );
	EXPECT_NEAR( manifold.GetDepth(), 1.5f, kTolerance );
}

TEST( ContactsTests, ASphereTouchesABoxFaceEdgeAndCorner )
{
	const OrientedBox box = MakeBox( Vec3::V_Zero, Vec3::V_One );
	ContactManifold   manifold;

	ASSERT_TRUE( GetContact( Sphere( Vec3( 0.3f, 1.4f, 0.2f ), 0.5f ), box, manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( 0.3f, 0.95f, 0.2f ) }, 0.1f );

	// Note: The distances are 0.3, 0.4 and 0.5, so the center is 0.5 from the edge
	ASSERT_TRUE( GetContact( Sphere( Vec3( 1.3f, 1.4f, 0.0f ), 0.6f ), box, manifold ) );
	ExpectNear( manifold.normal, Vec3( -0.6f, -0.8f, 0.0f ) );
	EXPECT_NEAR( manifold.GetDepth(), 0.1f, kTolerance );

	ASSERT_TRUE( GetContact( Sphere( Vec3( 1.1f, 1.1f, 1.1f ), 0.2f ), box, manifold ) );
	ExpectNear( manifold.normal, Normalize( -Vec3::V_One ) );
	EXPECT_NEAR( manifold.GetDepth(), 0.2f - 0.1f * sqrtf( 3.0f ), kTolerance );

	// Note: Near the corner, the box around the sphere overlaps but the sphere doesn't
	EXPECT_FALSE( GetContact( Sphere( Vec3( 1.15f, 1.15f, 1.15f ), 0.2f ), box, manifold ) );
}

TEST( ContactsTests, ASphereInsideABoxLeavesByTheNearestFace )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( Sphere( Vec3( 0.8f, 0.1f, 0.0f ), 0.5f ), MakeBox( Vec3::V_Zero, Vec3::V_One ), manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Right );
	ExpectPoints( manifold, { Vec3( 0.65f, 0.1f, 0.0f ) }, 0.7f );

	// Note: The center of the sphere is exactly on the surface
	ASSERT_TRUE( GetContact( Sphere( Vec3( 0.2f, 1.0f, 0.0f ), 0.5f ), MakeBox( Vec3::V_Zero, Vec3::V_One ), manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Up );
	EXPECT_NEAR( manifold.GetDepth(), 0.5f, kTolerance );
}

TEST( ContactsTests, ASphereTouchesACapsulesSideAndEnd )
{
	const Capsule   capsule = MakeCapsule( Vec3::V_Zero, Vec3::V_Up, 0.5f );
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( Sphere( Vec3( 0.9f, 0.4f, 0.0f ), 0.5f ), capsule, manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Right );
	ExpectPoints( manifold, { Vec3( 0.45f, 0.4f, 0.0f ) }, 0.1f );

	ASSERT_TRUE( GetContact( Sphere( Vec3( 0.0f, 1.9f, 0.0f ), 0.5f ), capsule, manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( 0.0f, 1.45f, 0.0f ) }, 0.1f );

	// Note: The center is on the capsule's axis, so the sphere is pushed out of the side
	ASSERT_TRUE( GetContact( Sphere( Vec3( 0.0f, 0.2f, 0.0f ), 0.5f ), capsule, manifold ) );
	EXPECT_NEAR( manifold.normal.y, 0.0f, kTolerance );
	EXPECT_NEAR( manifold.GetDepth(), 1.0f, kTolerance );
}

TEST( ContactsTests, CrossedCapsulesTouchAtOnePoint )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3::V_Zero, Vec3::V_Right, 0.5f ), MakeCapsule( Vec3( 0.2f, 0.8f, 0.0f ), Vec3::V_Back, 0.5f ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( 0.2f, 0.4f, 0.0f ) }, 0.2f );

	ASSERT_TRUE( GetContact( MakeCapsule( Vec3::V_Zero, Vec3::V_Right, 0.5f ), MakeCapsule( Vec3::V_Zero, Vec3::V_Back, 0.5f ), manifold ) );
	EXPECT_NEAR( fabsf( manifold.normal.y ), 1.0f, kTolerance );
	EXPECT_NEAR( manifold.GetDepth(), 1.0f, kTolerance );
}

TEST( ContactsTests, CapsulesSideBySideTouchAtBothEndsOfWhatTheyShare )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3::V_Zero, Vec3::V_Right, 0.5f ), MakeCapsule( Vec3( 0.5f, 0.9f, 0.0f ), Vec3::V_Right, 0.5f ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( -0.5f, 0.45f, 0.0f ), Vec3( 1.0f, 0.45f, 0.0f ) }, 0.1f );

	// Note: The capsules are end to end, so there is only one point
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3::V_Zero, Vec3::V_Right, 0.5f ), MakeCapsule( Vec3( 2.9f, 0.0f, 0.0f ), Vec3::V_Right, 0.5f ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Right );
	ExpectPoints( manifold, { Vec3( 1.45f, 0.0f, 0.0f ) }, 0.1f );
}

TEST( ContactsTests, ACapsuleLyingOnABoxTouchesAtBothEnds )
{
	const OrientedBox box = MakeBox( Vec3::V_Zero, Vec3( 2.0f, 1.0f, 2.0f ) );
	ContactManifold   manifold;
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3( 0.0f, 1.4f, 0.0f ), Vec3::V_Right, 0.5f ), box, manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( -1.0f, 0.95f, 0.0f ), Vec3( 1.0f, 0.95f, 0.0f ) }, 0.1f );
	EXPECT_NE( manifold.points[0].feature, manifold.points[1].feature );

	// Note: Only the part of the capsule over the box has points
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3( 1.5f, 1.4f, 0.0f ), Vec3::V_Right, 0.5f ), box, manifold ) );
	ExpectPoints( manifold, { Vec3( 0.5f, 0.95f, 0.0f ), Vec3( 2.0f, 0.95f, 0.0f ) }, 0.1f );
}

TEST( ContactsTests, ACapsuleStandingOnABoxTouchesAtOnePoint )
{
	const OrientedBox box = MakeBox( Vec3::V_Zero, Vec3( 2.0f, 1.0f, 2.0f ) );
	ContactManifold   manifold;
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3( 0.3f, 2.4f, 0.0f ), Vec3::V_Up, 0.5f ), box, manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( 0.3f, 0.95f, 0.0f ) }, 0.1f );

	// Note: Deep enough for the middle segment of the capsule to be inside the box
	ASSERT_TRUE( GetContact( MakeCapsule( Vec3( 0.3f, 1.9f, 0.0f ), Vec3::V_Up, 0.5f ), box, manifold ) );
	ExpectNear( manifold.normal, -Vec3::V_Up );
	EXPECT_NEAR( manifold.GetDepth(), 0.6f, kTolerance );
}

TEST( ContactsTests, ABoxOnABoxTouchesAtItsFourCorners )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( MakeBox( Vec3::V_Zero, Vec3( 2.0f, 1.0f, 2.0f ) ), MakeBox( Vec3( 0.3f, 1.9f, 0.2f ), Vec3::V_One ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( -0.7f, 0.95f, -0.8f ), Vec3( 1.3f, 0.95f, -0.8f ), Vec3( 1.3f, 0.95f, 1.2f ), Vec3( -0.7f, 0.95f, 1.2f ) }, 0.1f );
}

TEST( ContactsTests, ABoxOverAnEdgeIsCutThere )
{
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( MakeBox( Vec3::V_Zero, Vec3( 2.0f, 1.0f, 2.0f ) ), MakeBox( Vec3( 1.8f, 1.9f, 0.0f ), Vec3::V_One ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( 0.8f, 0.95f, -1.0f ), Vec3( 2.0f, 0.95f, -1.0f ), Vec3( 2.0f, 0.95f, 1.0f ), Vec3( 0.8f, 0.95f, 1.0f ) }, 0.1f );
}

TEST( ContactsTests, ABoxTurnedAnEighthKeepsFourOfItsEightPoints )
{
	// Note: The overlap of the two squares is an octagon
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( MakeBox( Vec3::V_Zero, Vec3::V_One ), MakeBox( Vec3( 0.0f, 1.9f, 0.0f ), Vec3::V_One, Vec3( 0.0f, 45.0f, 0.0f ) ), manifold ) );
	ASSERT_EQ( manifold.pointCount, 4u );

	Vec3 middle = Vec3::V_Zero;
	for( const ContactPoint& point : manifold.points )
	{
		EXPECT_NEAR( point.position.y, 0.95f, kTolerance );
		EXPECT_NEAR( point.depth, 0.1f, kTolerance );
		EXPECT_NEAR( Max( fabsf( point.position.x ), fabsf( point.position.z ) ), 1.0f, 1e-3f );
		middle += point.position * Scalar( 0.25f );
	}

	// Note: The points are around the center, so the box can rest on them
	EXPECT_LT( Vec2( middle.x, middle.z ).Length(), 0.3f );
}

TEST( ContactsTests, ABoxStandingOnItsCornerOrEdge )
{
	// Note: The lowest corner is sqrt( 3 ) under the center
	const float     tilt     = ToDegrees( atanf( sqrtf( 0.5f ) ) );
	const Quat      rotation = GetQuatFromEuler( Vec3( tilt, 0.0f, 0.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, 0.0f, 45.0f ) );
	ContactManifold manifold;
	const Vec3      center( 0.0f, 1.0f + sqrtf( 3.0f ) - 0.1f, 0.0f );
	ASSERT_TRUE( GetContact( MakeBox( Vec3::V_Zero, Vec3( 3.0f, 1.0f, 3.0f ) ), OrientedBox( center, GetMatrix33FromQuat( rotation ), Vec3::V_One ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	EXPECT_NEAR( manifold.GetDepth(), 0.1f, 1e-3f );
	for( u32 i = 0; i < manifold.pointCount; ++i )
	{
		EXPECT_LT( Vec2( manifold.points[i].position.x, manifold.points[i].position.z ).Length(), 0.2f );
	}

	ASSERT_TRUE( GetContact( MakeBox( Vec3::V_Zero, Vec3( 3.0f, 1.0f, 3.0f ) ), MakeBox( Vec3( 0.0f, 0.9f + sqrtf( 2.0f ), 0.0f ), Vec3::V_One, Vec3( 0.0f, 0.0f, 45.0f ) ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	EXPECT_NEAR( manifold.GetDepth(), 0.1f, 1e-3f );
	EXPECT_GE( manifold.pointCount, 2u );
}

TEST( ContactsTests, CrossedBoxEdgesTouchWhereTheyCross )
{
	// Note: An edge along z on top of the first box, and one along x under the second one
	const float     reach = sqrtf( 2.0f );
	ContactManifold manifold;
	ASSERT_TRUE( GetContact( MakeBox( Vec3::V_Zero, Vec3::V_One, Vec3( 0.0f, 0.0f, 45.0f ) ), MakeBox( Vec3( 0.3f, 2.0f * reach - 0.1f, 0.2f ), Vec3::V_One, Vec3( 45.0f, 0.0f, 0.0f ) ), manifold ) );
	ExpectNear( manifold.normal, Vec3::V_Up );
	ExpectPoints( manifold, { Vec3( 0.0f, reach - 0.05f, 0.2f ) }, 0.1f );
}

TEST( ContactsTests, RandomPairsAgreeWithIntersects )
{
	RandomShapes shapes;
	auto         makeSphere  = [&]() { return shapes.MakeSphere(); };
	auto         makeCapsule = [&]() { return shapes.MakeCapsule(); };
	auto         makeBox     = [&]() { return shapes.MakeBox(); };
	{
		SCOPED_TRACE( "sphere and sphere" );
		TestRandomPairs( makeSphere, makeSphere );
	}
	{
		SCOPED_TRACE( "sphere and capsule" );
		TestRandomPairs( makeSphere, makeCapsule );
	}
	{
		SCOPED_TRACE( "sphere and box" );
		TestRandomPairs( makeSphere, makeBox );
	}
	{
		SCOPED_TRACE( "capsule and capsule" );
		TestRandomPairs( makeCapsule, makeCapsule );
	}
	{
		SCOPED_TRACE( "capsule and box" );
		TestRandomPairs( makeCapsule, makeBox );
	}
	{
		SCOPED_TRACE( "box and capsule" );
		TestRandomPairs( makeBox, makeCapsule );
	}
	{
		SCOPED_TRACE( "box and box" );
		TestRandomPairs( makeBox, makeBox );
	}
}

TEST( ContactsTests, FeaturesStayWhileShapesSlide )
{
	const OrientedBox floor       = MakeBox( Vec3::V_Zero, Vec3( 3.0f, 1.0f, 3.0f ) );
	auto              getFeatures = [&]( const Vec3& center ) {
		ContactManifold manifold;
		EXPECT_TRUE( GetContact( floor, MakeBox( center, Vec3::V_One, Vec3( 0.0f, 20.0f, 0.0f ) ), manifold ) );
		std::set<ContactFeature> features;
		for( u32 i = 0; i < manifold.pointCount; ++i )
		{
			features.insert( manifold.points[i].feature );
		}
		return features;
	};
	const std::set<ContactFeature> features = getFeatures( Vec3( 0.0f, 1.95f, 0.0f ) );
	EXPECT_EQ( features.size(), 4u );
	EXPECT_EQ( getFeatures( Vec3( 0.2f, 1.93f, -0.1f ) ), features );
}

// Note: The bottom of the small box is on the middle of the top of the large one, tested in both orders
TEST( ContactsTests, FeaturesSayWhichCornersTouch )
{
	const BoxCollider    smallBox( Vec3( 0.5f, 0.5f, 0.5f ) );
	const BoxCollider    largeBox( Vec3( 2.0f, 0.5f, 2.0f ) );
	const RigidTransform smallPose( Vec3( 0.0f, 0.95f, 0.0f ), Quat::V_Identity );
	const std::set<u32>  bottom = { 0, 1, 4, 5 };
	for( const bool bSmallFirst : { false, true } )
	{
		SCOPED_TRACE( bSmallFirst );
		std::vector<ContactManifold> manifolds;
		if( bSmallFirst )
		{
			AddWorldContacts( smallBox, smallPose, largeBox, RigidTransform::V_Identity, manifolds );
		}
		else
		{
			AddWorldContacts( largeBox, RigidTransform::V_Identity, smallBox, smallPose, manifolds );
		}
		ASSERT_EQ( manifolds.size(), 1u );

		std::set<u32> corners;
		for( u32 i = 0; i < manifolds[0].pointCount; ++i )
		{
			const ContactFeature& feature = manifolds[0].points[i].feature;
			corners.insert( bSmallFirst ? feature.first : feature.second );
			EXPECT_EQ( bSmallFirst ? feature.second : feature.first, ContactFeature::kWhole );
		}
		EXPECT_EQ( corners, bottom );
	}
}

TEST( ContactsTests, TurningAManifoldAroundSwapsItsFeatures )
{
	ContactManifold manifold;
	manifold.AddPoint( Vec3::V_Zero, Vec3::V_Zero, { 3, 7 } );
	manifold.Flip();
	EXPECT_EQ( manifold.normal, -Vec3::V_Up );
	EXPECT_EQ( manifold.points[0].feature, ( ContactFeature{ 7, 3 } ) );
}

TEST( ContactsTests, AFlatFloorOfTrianglesActsAsOneFace )
{
	const CollisionMesh          floor = MakeFloor( 6 );
	std::vector<ContactManifold> manifolds;

	// Note: The box is over many triangles and their edges
	AddSurfaceContacts( MakeBox( Vec3( 0.2f, 0.9f, 0.1f ), Vec3::V_One ), floor, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	ExpectPoints( manifolds[0], { Vec3( -0.8f, -0.05f, -0.9f ), Vec3( 1.2f, -0.05f, -0.9f ), Vec3( 1.2f, -0.05f, 1.1f ), Vec3( -0.8f, -0.05f, 1.1f ) }, 0.1f );

	manifolds.clear();
	AddSurfaceContacts( MakeCapsule( Vec3( 0.2f, 0.4f, 0.1f ), Vec3::V_Right, 0.5f ), floor, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	EXPECT_NEAR( manifolds[0].GetDepth(), 0.1f, kTolerance );
	float from = 10.0f;
	float to   = -10.0f;
	for( u32 i = 0; i < manifolds[0].pointCount; ++i )
	{
		from = Min( from, manifolds[0].points[i].position.x );
		to   = Max( to, manifolds[0].points[i].position.x );
	}
	EXPECT_NEAR( from, -0.8f, kTolerance );
	EXPECT_NEAR( to, 1.2f, kTolerance );
}

TEST( ContactsTests, NothingCatchesOnTheEdgesInsideAFloor )
{
	const CollisionMesh                   floor = MakeFloor( 6 );
	std::mt19937                          random( 4 );
	std::uniform_real_distribution<float> place( -1.5f, 1.5f );
	std::uniform_real_distribution<float> depth( 0.0f, 0.3f );
	std::uniform_real_distribution<float> angle( -180.0f, 180.0f );
	for( u32 i = 0; i < 2000; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3 at( place( random ), 0.0f, place( random ) );

		std::vector<ContactManifold> manifolds;
		AddSurfaceContacts( Sphere( at + Vec3( 0.0f, 0.5f - depth( random ), 0.0f ), 0.5f ), floor, manifolds );
		ASSERT_EQ( manifolds.size(), 1u );
		ExpectNear( manifolds[0].normal, -Vec3::V_Up, 1e-3f );

		// Note: The box has any rotation, and its lowest corner is inside the floor
		OrientedBox box = MakeBox( at, Vec3( 0.5f, 0.3f, 0.4f ), Vec3( angle( random ), angle( random ), angle( random ) ) );
		box.center.y    = box.GetReach( Vec3::V_Up ) - depth( random ) * 0.5f;
		manifolds.clear();
		AddSurfaceContacts( box, floor, manifolds );
		for( const ContactManifold& manifold : manifolds )
		{
			EXPECT_LT( manifold.normal.y, -0.99f );
		}

		Capsule     capsule = MakeCapsule( at, GetQuatFromEuler( Vec3( angle( random ), 0.0f, angle( random ) ) ).Rotate( Vec3( 0.0f, 0.6f, 0.0f ) ), 0.3f );
		const float low     = Min( capsule.segment.a.y, capsule.segment.b.y ) - 0.3f;
		capsule             = Move( capsule, Vec3( 0.0f, -low - depth( random ) * 0.9f - 0.01f, 0.0f ) );
		manifolds.clear();
		AddSurfaceContacts( capsule, floor, manifolds );
		ASSERT_EQ( manifolds.size(), 1u );
		ExpectNear( manifolds[0].normal, -Vec3::V_Up, 1e-3f );
	}
}

TEST( ContactsTests, ABoxPushedIntoAFloorTouchesItsDepth )
{
	const CollisionMesh                   floor = MakeFloor( 6 );
	std::mt19937                          random( 9 );
	std::uniform_real_distribution<float> place( -1.5f, 1.5f );
	std::uniform_real_distribution<float> angle( -180.0f, 180.0f );
	for( u32 i = 0; i < 500; ++i )
	{
		SCOPED_TRACE( i );
		OrientedBox box = MakeBox( Vec3( place( random ), 0.0f, place( random ) ), Vec3( 0.5f, 0.3f, 0.4f ), Vec3( angle( random ), angle( random ), angle( random ) ) );
		box.center.y    = box.GetReach( Vec3::V_Up ) - 0.05f;

		std::vector<ContactManifold> manifolds;
		AddSurfaceContacts( box, floor, manifolds );
		ASSERT_FALSE( manifolds.empty() );
		float deepest = 0.0f;
		for( const ContactManifold& manifold : manifolds )
		{
			deepest = Max( deepest, manifold.GetDepth() );
		}
		EXPECT_NEAR( deepest, 0.05f, 2e-3f );
	}
}

// Note: The line of the cylinder's side and the triangle are both flat. GJK used to stop too early there, and missed the triangle under one end
TEST( ContactsTests, ACylinderLyingOnAMeshTouchesAtBothEnds )
{
	const MeshCollider                    mesh( new_shared<CollisionMesh>( MakeFloor( 10 ) ) );
	CylinderCollider                      cylinder( 0.5f, 0.6f );
	std::mt19937                          random( 3 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	for( int i = 0; i < 10000; ++i )
	{
		const Quat                   lying = GetQuatFromEuler( Vec3( 0.0f, unit( random ) * 180.0f, 90.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, unit( random ) * 180.0f, 0.0f ) );
		const RigidTransform         pose( Vec3( unit( random ) * 3.0f, 0.499f, unit( random ) * 3.0f ), lying );
		std::vector<ContactManifold> manifolds;
		AddWorldContacts( cylinder, pose, mesh, RigidTransform::V_Identity, manifolds );
		ASSERT_FALSE( manifolds.empty() ) << i;

		const Vec3 axis     = lying.Rotate( Vec3::V_Up );
		float      nearest  = FLT_MAX;
		float      farthest = -FLT_MAX;
		for( const ContactManifold& manifold : manifolds )
		{
			EXPECT_TRUE( IsClose( manifold.normal, Vec3::V_Down, 1e-4f ) ) << i;
			for( u32 j = 0; j < manifold.pointCount; ++j )
			{
				const float along = ( manifold.points[j].position - pose.position ).Dot( axis );
				nearest           = Min( nearest, along );
				farthest          = Max( farthest, along );
			}
		}
		EXPECT_LT( nearest, -0.59f ) << i;
		EXPECT_GT( farthest, 0.59f ) << i;
	}
}

TEST( ContactsTests, AMeshIsOnlySolidFromItsFront )
{
	const CollisionMesh          floor = MakeFloor( 4 );
	std::vector<ContactManifold> manifolds;
	AddSurfaceContacts( Sphere( Vec3( 0.2f, -0.1f, 0.1f ), 0.5f ), floor, manifolds );
	AddSurfaceContacts( MakeBox( Vec3( 0.2f, -0.1f, 0.1f ), Vec3::V_One ), floor, manifolds );
	AddSurfaceContacts( MakeCapsule( Vec3( 0.2f, -0.1f, 0.1f ), Vec3::V_Up, 0.5f ), floor, manifolds );
	EXPECT_TRUE( manifolds.empty() );
}

// Note: The middle of the shape goes through a triangle, and neither has any volume
TEST( ContactsTests, AMiddleInAFloorGoesOutItsFront )
{
	const CollisionMesh          floor = MakeFloor( 4 );
	std::vector<ContactManifold> manifolds;
	AddSurfaceContacts( Sphere( Vec3( 0.2f, 0.0f, 0.1f ), 0.5f ), floor, manifolds );
	AddSurfaceContacts( MakeCapsule( Vec3( 0.2f, 0.0f, 0.1f ), Vec3::V_Right, 0.5f ), floor, manifolds );
	ASSERT_EQ( manifolds.size(), 2u );
	for( const ContactManifold& manifold : manifolds )
	{
		ExpectNear( manifold.normal, -Vec3::V_Up );
		EXPECT_NEAR( manifold.GetDepth(), 0.5f, kTolerance );
	}

	// Note: Its middle goes through the floor, near the lower end
	manifolds.clear();
	AddSurfaceContacts( MakeCapsule( Vec3( 0.2f, 0.3f, 0.1f ), Vec3::V_Up, 0.5f ), floor, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	EXPECT_NEAR( manifolds[0].GetDepth(), 1.2f, kTolerance );
}

TEST( ContactsTests, AFloorsOuterEdgePushesSideways )
{
	const CollisionMesh          floor = MakeFloor( 2 );
	std::vector<ContactManifold> manifolds;
	AddSurfaceContacts( Sphere( Vec3( 1.3f, 0.4f, 0.2f ), 0.6f ), floor, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	ExpectNear( manifolds[0].normal, Vec3( -0.6f, -0.8f, 0.0f ) );
	EXPECT_NEAR( manifolds[0].GetDepth(), 0.1f, kTolerance );
}

TEST( ContactsTests, ACornerTouchesFromBothSides )
{
	const CollisionMesh wall = MakeFold( 90.0f );

	std::vector<ContactManifold> manifolds;
	AddSurfaceContacts( Sphere( Vec3( -0.4f, 0.45f, 0.1f ), 0.5f ), wall, manifolds );
	ASSERT_EQ( manifolds.size(), 2u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	EXPECT_NEAR( manifolds[0].GetDepth(), 0.05f, kTolerance );
	ExpectNear( manifolds[1].normal, Vec3::V_Right );
	EXPECT_NEAR( manifolds[1].GetDepth(), 0.1f, kTolerance );

	manifolds.clear();
	AddSurfaceContacts( MakeBox( Vec3( -0.9f, 0.95f, 0.1f ), Vec3::V_One ), wall, manifolds );
	ASSERT_EQ( manifolds.size(), 2u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	EXPECT_NEAR( manifolds[0].GetDepth(), 0.05f, kTolerance );
	EXPECT_EQ( manifolds[0].pointCount, 4u );
	ExpectNear( manifolds[1].normal, Vec3::V_Right );
	EXPECT_NEAR( manifolds[1].GetDepth(), 0.1f, kTolerance );
	EXPECT_EQ( manifolds[1].pointCount, 4u );
}

TEST( ContactsTests, ARidgePushesUpFromItsEdge )
{
	// Note: A roof with its ridge along z, at x 0
	const CollisionMesh          roof = CollisionMesh( { Vec3( -2.0f, -2.0f, -2.0f ), Vec3( -2.0f, -2.0f, 2.0f ), Vec3( 0.0f, 0.0f, 2.0f ), Vec3( 0.0f, 0.0f, -2.0f ), Vec3( 2.0f, -2.0f, 2.0f ), Vec3( 2.0f, -2.0f, -2.0f ) },
	                                                   { 0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 4, 5 } );
	std::vector<ContactManifold> manifolds;
	AddSurfaceContacts( Sphere( Vec3( 0.0f, 0.4f, 0.1f ), 0.5f ), roof, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	EXPECT_NEAR( manifolds[0].GetDepth(), 0.1f, kTolerance );
	EXPECT_EQ( manifolds[0].pointCount, 1u );

	manifolds.clear();
	AddSurfaceContacts( MakeBox( Vec3( 0.0f, 0.9f, 0.1f ), Vec3::V_One ), roof, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	ExpectNear( manifolds[0].normal, -Vec3::V_Up );
	EXPECT_NEAR( manifolds[0].GetDepth(), 0.1f, kTolerance );
}

// Note: A capsule without height is also a sphere, but it uses GJK
TEST( ContactsTests, ASphereOnACylinderMatchesGjk )
{
	RandomShapes shapes;
	u32          touching = 0;
	for( u32 i = 0; i < 5000; ++i )
	{
		SCOPED_TRACE( i );
		const float                  radius = shapes.MakeSize() * 0.5f;
		const CylinderCollider       cylinderCollider( shapes.MakeSize(), shapes.MakeSize() );
		const SphereCollider         sphereCollider( radius );
		const CapsuleCollider        capsuleCollider( radius, 0.0f );
		const RigidTransform         cylinderPose( shapes.MakePosition() * Scalar( 0.5f ), shapes.MakeRotation() );
		RigidTransform               spherePose( shapes.MakePosition(), Quat::V_Identity );
		std::vector<ContactManifold> manifolds;
		std::vector<ContactManifold> expected;
		AddWorldContacts( cylinderCollider, cylinderPose, sphereCollider, spherePose, manifolds );
		AddWorldContacts( cylinderCollider, cylinderPose, capsuleCollider, spherePose, expected );

		// Note: When they barely touch, both answers are right
		if( manifolds.size() != expected.size() )
		{
			EXPECT_LT( ( manifolds.empty() ? expected : manifolds )[0].GetDepth(), 0.002f );
			continue;
		}
		if( manifolds.empty() )
			continue;

		++touching;
		EXPECT_NEAR( manifolds[0].GetDepth(), expected[0].GetDepth(), 0.002f );

		// Note: Moving by the depth along the normal is enough to part them
		spherePose.position += manifolds[0].normal * Scalar( manifolds[0].GetDepth() + 1e-3f );
		EXPECT_FALSE( AreTouching( cylinderCollider, cylinderPose, sphereCollider, spherePose ) );
	}
	EXPECT_GT( touching, 500u );
}

TEST( ContactsTests, ShapesMeetInAnyOrderAndPose )
{
	const RigidTransform firstPose( Vec3( 0.3f, 0.75f, -0.2f ), GetQuatFromEuler( Vec3( 10.0f, 30.0f, 20.0f ) ) );
	const RigidTransform secondPose( Vec3( 0.5f, 0.35f, 0.1f ), GetQuatFromEuler( Vec3( -5.0f, 60.0f, 8.0f ) ) );

	const shared<const CollisionMesh> mesh = new_shared<CollisionMesh>( MakeFloor( 6 ) );
	const shared<const CollisionHull> hull = new_shared<CollisionHull>( ConvexHull( { Vec3( -0.5f, -0.4f, -0.5f ), Vec3( 0.6f, -0.5f, -0.4f ), Vec3( 0.0f, -0.4f, 0.6f ), Vec3( 0.1f, 0.7f, 0.0f ), Vec3( 0.5f, 0.3f, 0.3f ) } ) );
	SphereCollider                    spheres[2];
	BoxCollider                       boxes[2];
	CapsuleCollider                   capsules[2];
	CylinderCollider                  cylinders[2];
	MeshCollider                      meshes[2] = { MeshCollider( mesh ), MeshCollider( mesh ) };
	HullCollider                      hulls[2]  = { HullCollider( hull ), HullCollider( hull ) };
	Collider*                         firsts[]  = { &spheres[0], &boxes[0], &capsules[0], &meshes[0], &hulls[0], &cylinders[0] };
	Collider*                         seconds[] = { &spheres[1], &boxes[1], &capsules[1], &meshes[1], &hulls[1], &cylinders[1] };
	for( const Collider* firstCollider : firsts )
	{
		for( const Collider* secondCollider : seconds )
		{
			const ColliderType firstType  = firstCollider->GetType();
			const ColliderType secondType = secondCollider->GetType();
			SCOPED_TRACE( static_cast<int>( firstType ) * 10 + static_cast<int>( secondType ) );
			// Note: When both poses move together, the contacts have to move with them
			const RigidTransform         turn( Vec3( 3.0f, -2.0f, 1.0f ), GetQuatFromEuler( Vec3( 40.0f, -70.0f, 25.0f ) ) );
			std::vector<ContactManifold> contacts;
			std::vector<ContactManifold> flipped;
			std::vector<ContactManifold> turned;
			AddWorldContacts( *firstCollider, firstPose, *secondCollider, secondPose, contacts );
			AddWorldContacts( *secondCollider, secondPose, *firstCollider, firstPose, flipped );
			EXPECT_EQ( AreTouching( *firstCollider, firstPose, *secondCollider, secondPose ), !contacts.empty() );
			AddWorldContacts( *firstCollider, turn * firstPose, *secondCollider, turn * secondPose, turned );
			if( firstType == ColliderType::Mesh && secondType == ColliderType::Mesh )
			{
				EXPECT_TRUE( contacts.empty() );
				continue;
			}

			// Note: The first shape is in front of the mesh. When the first one is the mesh, the other shape is behind it
			EXPECT_EQ( contacts.empty(), firstType == ColliderType::Mesh );
			ASSERT_EQ( flipped.size(), contacts.size() );
			ASSERT_EQ( turned.size(), contacts.size() );

			// Note: Around a curve, the tolerance of EPA changes the normal and the points much more than the depth
			const float tolerance = firstCollider->IsCurved() || secondCollider->IsCurved() ? 5e-3f : 1e-3f;
			for( u64 i = 0; i < contacts.size(); ++i )
			{
				ExpectNear( flipped[i].normal, -contacts[i].normal, tolerance );
				EXPECT_NEAR( flipped[i].GetDepth(), contacts[i].GetDepth(), 1e-3f );
				if( secondType == ColliderType::Mesh )
				{
					// Note: The contacts of a mesh are always found in its own space
					ExpectNear( flipped[i].points[0].position, contacts[i].points[0].position, 1e-5f );
				}
				ExpectNear( turned[i].normal, TransformDirection( turn, contacts[i].normal ), tolerance );
				EXPECT_NEAR( turned[i].GetDepth(), contacts[i].GetDepth(), 1e-3f );
				ExpectNear( turned[i].points[0].position, TransformPoint( turn, contacts[i].points[0].position ), tolerance );
			}
		}
	}
}

// Note: Uses positions that a float can store exactly there, as at 8 km it only has a precision of about a millimeter
TEST( ContactsTests, ContactsAreTheSameFarFromTheOrigin )
{
	const Vec3           far( 8192.0f, 0.0f, -8192.0f );
	const RigidTransform firstPose( Vec3( 0.25f, 0.75f, -0.25f ), GetQuatFromEuler( Vec3( 10.0f, 30.0f, 20.0f ) ) );
	const RigidTransform secondPose( Vec3( 0.5f, 0.375f, 0.125f ), GetQuatFromEuler( Vec3( -5.0f, 60.0f, 8.0f ) ) );
	const RigidTransform farFirstPose( firstPose.position + far, firstPose.rotation );
	const RigidTransform farSecondPose( secondPose.position + far, secondPose.rotation );

	const BoxCollider      box;
	const SphereCollider   sphere;
	const CylinderCollider cylinder;
	const MeshCollider     mesh( new_shared<CollisionMesh>( MakeFloor( 6 ) ) );
	const Collider*        colliders[] = { &box, &sphere, &cylinder, &mesh };
	for( const Collider* first : colliders )
	{
		for( const Collider* second : colliders )
		{
			SCOPED_TRACE( static_cast<int>( first->GetType() ) * 10 + static_cast<int>( second->GetType() ) );
			std::vector<ContactManifold> contacts;
			std::vector<ContactManifold> farContacts;
			AddContacts( *first, firstPose, *second, secondPose, contacts );
			AddContacts( *first, farFirstPose, *second, farSecondPose, farContacts );
			ASSERT_EQ( farContacts.size(), contacts.size() );
			for( u64 i = 0; i < contacts.size(); ++i )
			{
				ASSERT_EQ( farContacts[i].pointCount, contacts[i].pointCount );
				EXPECT_TRUE( farContacts[i].normal == contacts[i].normal );
				for( u32 k = 0; k < contacts[i].pointCount; ++k )
				{
					EXPECT_TRUE( farContacts[i].points[k].position == contacts[i].points[k].position );
					EXPECT_EQ( farContacts[i].points[k].depth, contacts[i].points[k].depth );
				}
			}
		}
	}
}

// Note: Moves the shapes apart along the normal from where they just touch, by less than the margin and by more
TEST( ContactsTests, ShapesApartByLessThanTheMarginHaveTheGapAsADepth )
{
	constexpr float kMargin = ContactManifold::kMargin;

	const shared<const CollisionMesh> mesh = new_shared<CollisionMesh>( MakeFloor( 6 ) );
	const shared<const CollisionHull> hull = new_shared<CollisionHull>( ConvexHull( { Vec3( -0.5f, -0.4f, -0.5f ), Vec3( 0.6f, -0.5f, -0.4f ), Vec3( 0.0f, -0.4f, 0.6f ), Vec3( 0.1f, 0.7f, 0.0f ), Vec3( 0.5f, 0.3f, 0.3f ) } ) );
	SphereCollider                    sphere( 0.4f );
	BoxCollider                       box( Vec3( 0.5f, 0.3f, 0.4f ) );
	CapsuleCollider                   capsule( 0.3f, 0.4f );
	CylinderCollider                  cylinder( 0.4f, 0.3f );
	HullCollider                      hullCollider( hull );
	MeshCollider                      meshCollider( mesh );
	SphereCollider                    otherSphere( 0.3f );
	BoxCollider                       otherBox( Vec3( 0.3f, 0.4f, 0.2f ) );
	CapsuleCollider                   otherCapsule( 0.2f, 0.3f );
	CylinderCollider                  otherCylinder( 0.3f, 0.5f );
	HullCollider                      otherHull( hull );
	Collider*                         firsts[]  = { &sphere, &box, &capsule, &cylinder, &hullCollider };
	Collider*                         seconds[] = { &otherSphere, &otherBox, &otherCapsule, &otherCylinder, &otherHull, &meshCollider };

	RandomShapes shapes;
	for( const Collider* firstCollider : firsts )
	{
		for( const Collider* secondCollider : seconds )
		{
			const bool bMesh = secondCollider == &meshCollider;
			for( int i = 0; i < 30; ++i )
			{
				SCOPED_TRACE( static_cast<int>( firstCollider->GetType() ) * 1000 + static_cast<int>( secondCollider->GetType() ) * 100 + i );
				const Quat firstTurn  = shapes.MakeRotation();
				const Quat secondTurn = bMesh ? Quat::V_Identity : shapes.MakeRotation();
				Vec3       away       = Normalize( shapes.MakePosition() );
				away                  = bMesh ? Normalize( Vec3( away.x * 0.3f, -1.0f, away.z * 0.3f ) ) : away;

				// Note: Where the shapes just touch. When the first one is a mesh, the other one is in front of it
				const RigidTransform firstPose( Vec3::V_Zero, firstTurn );
				RigidTransform       secondPose( Vec3::V_Zero, secondTurn );
				float                touching = 0.0f;
				float                apart    = 3.0f;
				for( int step = 0; step < 40; ++step )
				{
					const float middle               = ( touching + apart ) * 0.5f;
					secondPose.position              = away * Scalar( middle );
					const bool bTouching             = AreTouching( *firstCollider, firstPose, *secondCollider, secondPose );
					( bTouching ? touching : apart ) = middle;
				}
				std::vector<ContactManifold> manifolds;
				AddWorldContacts( *firstCollider, firstPose, *secondCollider, secondPose, manifolds, kMargin );
				ASSERT_FALSE( manifolds.empty() );
				Vec3 normal = manifolds[0].normal;
				for( const ContactManifold& manifold : manifolds )
				{
					normal = manifold.GetDepth() > manifolds[0].GetDepth() ? manifold.normal : normal;
				}

				const float gap     = kMargin * 0.5f;
				secondPose.position = away * Scalar( apart ) + normal * Scalar( gap );
				EXPECT_FALSE( AreTouching( *firstCollider, firstPose, *secondCollider, secondPose ) );
				manifolds.clear();
				AddWorldContacts( *firstCollider, firstPose, *secondCollider, secondPose, manifolds, kMargin );
				ASSERT_FALSE( manifolds.empty() );
				float depth = -FLT_MAX;
				for( const ContactManifold& manifold : manifolds )
				{
					EXPECT_FALSE( manifold.IsTouching() );
					for( u32 j = 0; j < manifold.pointCount; ++j )
					{
						EXPECT_GE( manifold.points[j].depth, -kMargin - 1e-3f );
					}
					depth = Max( depth, manifold.GetDepth() );
				}

				EXPECT_NEAR( depth, -gap, 1e-3f );

				manifolds.clear();
				secondPose.position = away * Scalar( apart ) + normal * Scalar( kMargin * 1.5f );
				AddWorldContacts( *firstCollider, firstPose, *secondCollider, secondPose, manifolds, kMargin );
				EXPECT_TRUE( manifolds.empty() );
			}
		}
	}
}

// Note: The margin is as large as for fast bodies, so many shapes are near each other sideways and not in front
TEST( ContactsTests, PointsOfShapesApartAreOnBoth )
{
	constexpr float kMargin = 0.3f;

	const MeshCollider floorMesh( new_shared<CollisionMesh>( MakeFloor( 6 ) ) );
	const OrientedBox  floorBox = MakeBox( Vec3::V_Zero, Vec3( 3.0f, 0.0f, 3.0f ) );
	RandomShapes       shapes;
	u32                apartCount = 0;
	for( int i = 0; i < 3000; ++i )
	{
		SCOPED_TRACE( i );
		const OrientedBox box    = shapes.MakeBox();
		const OrientedBox second = shapes.MakeBox();

		// Note: In every other pair the box is flat over the floor, like one that falls on it
		const Matrix33    turn = i % 2 == 0 ? box.axes : GetMatrix33FromQuat( GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ), 0.0f ) ) );
		const OrientedBox above( box.center + Vec3::V_Up, turn, box.halfSize );

		std::vector<ContactManifold> onBox;
		std::vector<ContactManifold> onFloor;
		const ColliderAndPose        boxCollider    = MakeCollider( box );
		const ColliderAndPose        secondCollider = MakeCollider( second );
		const ColliderAndPose        aboveCollider  = MakeCollider( above );
		if( !Intersects( box, second ) )
		{
			AddWorldContacts( *boxCollider.collider, boxCollider.pose, *secondCollider.collider, secondCollider.pose, onBox, kMargin );
		}
		if( !AreTouching( *aboveCollider.collider, aboveCollider.pose, floorMesh, RigidTransform::V_Identity ) )
		{
			AddWorldContacts( *aboveCollider.collider, aboveCollider.pose, floorMesh, RigidTransform::V_Identity, onFloor, kMargin );
		}
		for( const ContactManifold& manifold : onBox )
		{
			EXPECT_TRUE( IsOnBoth( manifold, box, second ) );
		}
		for( const ContactManifold& manifold : onFloor )
		{
			EXPECT_TRUE( IsOnBoth( manifold, above, floorBox ) );
		}
		apartCount += static_cast<u32>( onBox.size() + onFloor.size() );
	}
	EXPECT_GT( apartCount, 500u );
}

TEST( ContactsTests, TheMarginLeavesTheContactOfOverlappingShapes )
{
	const shared<const CollisionHull> hull         = new_shared<CollisionHull>( ConvexHull( { Vec3( -0.5f, -0.4f, -0.5f ), Vec3( 0.6f, -0.5f, -0.4f ), Vec3( 0.0f, -0.4f, 0.6f ), Vec3( 0.1f, 0.7f, 0.0f ), Vec3( 0.5f, 0.3f, 0.3f ) } ) );
	SphereCollider                    spheres[2]   = { SphereCollider( 0.4f ), SphereCollider( 0.3f ) };
	BoxCollider                       boxes[2]     = { BoxCollider( Vec3( 0.5f, 0.3f, 0.4f ) ), BoxCollider( Vec3( 0.3f, 0.4f, 0.2f ) ) };
	CapsuleCollider                   capsules[2]  = { CapsuleCollider( 0.3f, 0.4f ), CapsuleCollider( 0.2f, 0.3f ) };
	CylinderCollider                  cylinders[2] = { CylinderCollider( 0.4f, 0.3f ), CylinderCollider( 0.3f, 0.5f ) };
	HullCollider                      hulls[2]     = { HullCollider( hull ), HullCollider( hull ) };
	Collider*                         firsts[]     = { &spheres[0], &boxes[0], &capsules[0], &cylinders[0], &hulls[0] };
	Collider*                         seconds[]    = { &spheres[1], &boxes[1], &capsules[1], &cylinders[1], &hulls[1] };

	RandomShapes shapes;
	u32          touching = 0;
	for( const Collider* firstCollider : firsts )
	{
		for( const Collider* secondCollider : seconds )
		{
			for( int i = 0; i < 100; ++i )
			{
				SCOPED_TRACE( static_cast<int>( firstCollider->GetType() ) * 1000 + static_cast<int>( secondCollider->GetType() ) * 100 + i );
				const RigidTransform         firstPose( Vec3::V_Zero, shapes.MakeRotation() );
				const RigidTransform         secondPose( shapes.MakePosition() * Scalar( 0.6f ), shapes.MakeRotation() );
				std::vector<ContactManifold> exact;
				std::vector<ContactManifold> near;
				AddWorldContacts( *firstCollider, firstPose, *secondCollider, secondPose, exact );
				AddWorldContacts( *firstCollider, firstPose, *secondCollider, secondPose, near, ContactManifold::kMargin );
				if( exact.empty() )
					continue;

				// Note: The margin can add points that are a bit apart, so the four that are kept can be others
				++touching;
				ASSERT_EQ( near.size(), 1u );
				ExpectNear( near[0].normal, exact[0].normal, 1e-4f );
				EXPECT_NEAR( near[0].GetDepth(), exact[0].GetDepth(), 1e-4f );
				EXPECT_GE( near[0].pointCount, exact[0].pointCount );
			}
		}
	}
	EXPECT_GT( touching, 1000u );
}
