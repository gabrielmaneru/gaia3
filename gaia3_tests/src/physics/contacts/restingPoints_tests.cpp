#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/shapes/convexHull.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/collider/triangleCollider.h>
#include <physics/contacts/contacts.h>
#include <physics/contacts/restingPoints.h>
#include <physics/shapes/collisionHull.h>

#include <gtest/gtest.h>

#include <math.h>
#include <random>
#include <set>
#include <vector>

namespace
{
std::set<u32> GetFeatures( const ShapeFace& points )
{
	std::set<u32> features;
	for( const SupportPointInfo& corner : points.corners )
	{
		features.insert( corner.feature );
	}
	EXPECT_EQ( features.size(), points.corners.size() );
	return features;
}

std::set<u32> FindFeatures( const Collider& collider, const Vec3& direction )
{
	ShapeFace points;
	GetRestingPoints( collider, direction, points );
	return GetFeatures( points );
}

RigidTransform MakePose( const Vec3& position, const Vec3& angles )
{
	return RigidTransform( position, GetQuatFromEuler( angles ) );
}
} // namespace

TEST( RestingPointsTests, ABoxRestsOnAFaceAnEdgeOrACorner )
{
	BoxCollider box( Vec3( 0.5f, 1.0f, 2.0f ) );
	box.SetPose( MakePose( Vec3( 3.0f, -2.0f, 1.0f ), Vec3( 25.0f, 70.0f, -40.0f ) ) );
	const Quat rotation = box.GetPose().rotation;

	using Features = std::set<u32>;
	EXPECT_EQ( FindFeatures( box, rotation.Rotate( Vec3::V_Up ) ), ( Features{ 2, 3, 6, 7 } ) );
	EXPECT_EQ( FindFeatures( box, rotation.Rotate( -Vec3::V_Right ) ), ( Features{ 0, 3, 4, 7 } ) );
	EXPECT_EQ( FindFeatures( box, rotation.Rotate( Normalize( Vec3( 1.0f, 1.0f, 0.0f ) ) ) ), ( Features{ 2, 6 } ) );
	EXPECT_EQ( FindFeatures( box, rotation.Rotate( Normalize( Vec3( 1.0f, 1.0f, 1.0f ) ) ) ), ( Features{ 6 } ) );

	// Note: One degree off is still its face, and four aren't
	EXPECT_EQ( FindFeatures( box, rotation.Rotate( Normalize( Vec3( 0.0f, 1.0f, 0.017f ) ) ) ).size(), 4u );
	EXPECT_EQ( FindFeatures( box, rotation.Rotate( Normalize( Vec3( 0.0f, 1.0f, 0.07f ) ) ) ).size(), 2u );
}

TEST( RestingPointsTests, ARoundOneRestsOnItsEnds )
{
	SphereCollider  sphere;
	CapsuleCollider capsule;
	ShapeFace       face;
	ShapeFace       points;
	GetRestingPoints( sphere, Vec3::V_Down, points );
	EXPECT_EQ( points.corners.size(), 1u );
	EXPECT_FALSE( GetRestingFace( sphere, points, face ) );

	EXPECT_EQ( FindFeatures( capsule, Vec3::V_Down ), std::set<u32>{ 0 } );
	EXPECT_EQ( FindFeatures( capsule, Vec3::V_Up ), std::set<u32>{ 1 } );
	GetRestingPoints( capsule, Vec3::V_Right, points );
	EXPECT_EQ( points.corners.size(), 2u );
	EXPECT_FALSE( GetRestingFace( capsule, points, face ) );
}

TEST( RestingPointsTests, ATriangleRestsOnEitherSide )
{
	const Triangle         triangle( Vec3::V_Zero, Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ) );
	const TriangleCollider collider( triangle );
	for( const Vec3& direction : { triangle.GetNormal(), -triangle.GetNormal() } )
	{
		ShapeFace points;
		ShapeFace face;
		GetRestingPoints( collider, direction, points );
		ASSERT_TRUE( GetRestingFace( collider, points, face ) );
		EXPECT_EQ( GetFeatures( face ), ( std::set<u32>{ 0, 1, 2 } ) );
		EXPECT_TRUE( IsClose( face.normal, direction, 1e-5f ) );
	}
}

TEST( RestingPointsTests, AHullRestsOnAnyOfItsFaces )
{
	std::mt19937                          random( 5 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	u32                                   faces = 0;
	u32                                   exact = 0;
	for( u32 i = 0; i < 50; ++i )
	{
		std::vector<Vec3> cloud;
		for( u32 j = 0; j < 60; ++j )
		{
			cloud.push_back( Vec3( unit( random ), unit( random ), unit( random ) ) );
		}
		HullCollider collider( new_shared<CollisionHull>( ConvexHull( cloud, 32 ) ) );
		collider.SetPose( MakePose( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( i * 31.0f, i * 17.0f, i * 7.0f ) ) );

		const ConvexHull& hull = collider.GetHull()->GetHull();
		for( u32 j = 0; j < hull.GetPlanes().size(); ++j )
		{
			SCOPED_TRACE( testing::Message() << i << " face " << j );
			const Vec3 normal = collider.GetPose().rotation.Rotate( hull.GetPlanes()[j].normal );
			ShapeFace  points;
			ShapeFace  face;
			GetRestingPoints( collider, normal, points );
			ASSERT_TRUE( GetRestingFace( collider, points, face ) );

			EXPECT_TRUE( IsClose( face.normal, normal, 0.03f ) );

			// Note: Every corner the face has, and none of the ones around it
			const std::vector<u32> corners = hull.GetMesh().GetFaceCorners( j );
			exact += GetFeatures( face ) == std::set<u32>( corners.begin(), corners.end() ) ? 1 : 0;
			++faces;
		}
	}
	EXPECT_GT( faces, 1000u );

	// Note: The rest are nearly flat with one around them, less than a millimeter apart
	EXPECT_GT( exact, faces * 95 / 100 );
}

TEST( RestingPointsTests, ACapsuleAlongAnEdgeTouchesAtBothEnds )
{
	// Note: The box stands on an edge, with another one up along Z
	BoxCollider     box( Vec3( 0.5f, 0.5f, 2.0f ) );
	CapsuleCollider capsule( 0.25f, 0.5f );
	const float     top = sqrtf( 0.5f );
	box.SetPose( MakePose( Vec3::V_Zero, Vec3( 0.0f, 0.0f, 45.0f ) ) );
	capsule.SetPose( MakePose( Vec3( 0.0f, top + 0.24f, 0.0f ), Vec3( 90.0f, 0.0f, 0.0f ) ) );

	for( const bool bBoxFirst : { false, true } )
	{
		SCOPED_TRACE( bBoxFirst );
		std::vector<ContactManifold> manifolds;
		AddContacts( bBoxFirst ? static_cast<Collider&>( box ) : capsule, bBoxFirst ? static_cast<Collider&>( capsule ) : box, manifolds );
		ASSERT_EQ( manifolds.size(), 1u );
		EXPECT_TRUE( IsClose( manifolds[0].normal, bBoxFirst ? Vec3::V_Up : Vec3::V_Down, 1e-3f ) );
		ASSERT_EQ( manifolds[0].pointCount, 2u );
		EXPECT_NEAR( fabsf( manifolds[0].points[0].position.z - manifolds[0].points[1].position.z ), 1.0f, 1e-3f );
		EXPECT_NE( manifolds[0].points[0].feature, manifolds[0].points[1].feature );
		for( u32 i = 0; i < 2; ++i )
		{
			EXPECT_NEAR( manifolds[0].points[i].depth, 0.01f, 1e-3f );
		}
	}

	// Note: Across it they only cross at one
	capsule.SetPose( MakePose( Vec3( 0.0f, top + 0.24f, 0.0f ), Vec3( 0.0f, 0.0f, 90.0f ) ) );
	std::vector<ContactManifold> manifolds;
	AddContacts( capsule, box, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	EXPECT_EQ( manifolds[0].pointCount, 1u );
}

TEST( RestingPointsTests, ACylinderRestsRightUnderItsAxis )
{
	std::mt19937                          random( 5 );
	std::uniform_real_distribution<float> angle( -180.0f, 180.0f );
	BoxCollider                           box( Vec3( 5.0f, 0.5f, 5.0f ) );
	for( u32 i = 0; i < 200; ++i )
	{
		SCOPED_TRACE( i );

		// Note: Lying on the floor, turned and rolled any way
		CylinderCollider cylinder( 0.5f, 0.6f );
		cylinder.SetPose( RigidTransform( Vec3( 0.3f, 0.99f, 0.2f ), GetQuatFromEuler( Vec3( 0.0f, angle( random ), 0.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, angle( random ), 0.0f ) ) ) );
		const Vec3 axis = cylinder.GetPose().rotation.Rotate( Vec3::V_Up );

		for( const bool bBoxFirst : { false, true } )
		{
			std::vector<ContactManifold> manifolds;
			AddContacts( bBoxFirst ? static_cast<Collider&>( box ) : cylinder, bBoxFirst ? static_cast<Collider&>( cylinder ) : box, manifolds );
			ASSERT_EQ( manifolds.size(), 1u );
			EXPECT_TRUE( IsClose( manifolds[0].normal, bBoxFirst ? Vec3::V_Up : Vec3::V_Down, 1e-5f ) );
			ASSERT_EQ( manifolds[0].pointCount, 2u );
			for( u32 j = 0; j < 2; ++j )
			{
				const Vec3 offset = manifolds[0].points[j].position - cylinder.GetPose().position;
				EXPECT_NEAR( fabsf( offset.Dot( axis ) ), 0.6f, 1e-3f );
				EXPECT_NEAR( offset.Dot( Cross( axis, Vec3::V_Up ) ), 0.0f, 1e-3f );
				EXPECT_NEAR( manifolds[0].points[j].depth, 0.01f, 1e-4f );
			}
		}
	}
}

TEST( RestingPointsTests, ACylinderStandsOnTheSamePointsOfItsRim )
{
	CylinderCollider cylinder( 0.5f, 0.6f );
	const auto       findFeatures = [&]( const Vec3& euler ) {
		cylinder.SetPose( MakePose( Vec3::V_Zero, euler ) );
		return FindFeatures( cylinder, Vec3::V_Down );
	};
	const std::set<u32> standing = findFeatures( Vec3::V_Zero );
	EXPECT_GE( standing.size(), 4u );
	EXPECT_LE( standing.size(), 16u );

	// Note: Rocking less than the tilt doesn't change them, and the other cap has its own
	EXPECT_EQ( findFeatures( Vec3( 0.01f, 0.0f, 0.0f ) ), standing );
	EXPECT_EQ( findFeatures( Vec3( 0.0f, 0.0f, -0.01f ) ), standing );
	for( const u32 feature : findFeatures( Vec3( 180.0f, 0.0f, 0.0f ) ) )
	{
		EXPECT_FALSE( standing.contains( feature ) );
	}

	cylinder.SetPose( RigidTransform::V_Identity );
	ShapeFace points;
	ShapeFace face;
	GetRestingPoints( cylinder, Vec3::V_Down, points );
	ASSERT_TRUE( GetRestingFace( cylinder, points, face ) );
	EXPECT_TRUE( IsClose( face.normal, Vec3::V_Down, 1e-5f ) );

	// Note: Leaning it only touches at one, right under the rest
	for( int i = 0; i < 40; ++i )
	{
		const Quat lean = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 20.0f ) );
		cylinder.SetPose( RigidTransform( Vec3::V_Zero, lean * GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ) * 9.0f, 0.0f ) ) ) );
		GetRestingPoints( cylinder, Vec3::V_Down, points );
		ASSERT_EQ( points.corners.size(), 1u );
		EXPECT_TRUE( IsClose( points.GetCorner( 0 ), lean.Rotate( Vec3( -0.5f, -0.6f, 0.0f ) ), 1e-3f ) ) << i;
	}
}
