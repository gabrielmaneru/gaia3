#include "testContacts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/cylinderCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/contacts/restingPoints.h>
#include <core/physics/shapes/collisionHull.h>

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

std::set<u32> FindFeatures( const Collider& collider, const RigidTransform& pose, const Vec3& direction )
{
	ShapeFace points;
	GetRestingPoints( collider, pose, direction, points );
	return GetFeatures( points );
}

RigidTransform MakePose( const Vec3& position, const Vec3& angles )
{
	return RigidTransform( position, GetQuatFromEuler( angles ) );
}
} // namespace

TEST( RestingPointsTests, ABoxRestsOnAFaceAnEdgeOrACorner )
{
	const BoxCollider    collider( Vec3( 0.5f, 1.0f, 2.0f ) );
	const RigidTransform boxPose  = MakePose( Vec3( 3.0f, -2.0f, 1.0f ), Vec3( 25.0f, 70.0f, -40.0f ) );
	const Quat           rotation = boxPose.rotation;

	using Features = std::set<u32>;
	EXPECT_EQ( FindFeatures( collider, boxPose, rotation.Rotate( Vec3::V_Up ) ), ( Features{ 2, 3, 6, 7 } ) );
	EXPECT_EQ( FindFeatures( collider, boxPose, rotation.Rotate( -Vec3::V_Right ) ), ( Features{ 0, 3, 4, 7 } ) );
	EXPECT_EQ( FindFeatures( collider, boxPose, rotation.Rotate( Normalize( Vec3( 1.0f, 1.0f, 0.0f ) ) ) ), ( Features{ 2, 6 } ) );
	EXPECT_EQ( FindFeatures( collider, boxPose, rotation.Rotate( Normalize( Vec3( 1.0f, 1.0f, 1.0f ) ) ) ), ( Features{ 6 } ) );

	// Note: At one degree it still rests on the face, and at four degrees it doesn't
	EXPECT_EQ( FindFeatures( collider, boxPose, rotation.Rotate( Normalize( Vec3( 0.0f, 1.0f, 0.017f ) ) ) ).size(), 4u );
	EXPECT_EQ( FindFeatures( collider, boxPose, rotation.Rotate( Normalize( Vec3( 0.0f, 1.0f, 0.07f ) ) ) ).size(), 2u );
}

TEST( RestingPointsTests, ARoundOneRestsOnItsEnds )
{
	const SphereCollider  sphereCollider;
	const CapsuleCollider capsuleCollider;
	ShapeFace             face;
	ShapeFace             points;
	GetRestingPoints( sphereCollider, RigidTransform::V_Identity, Vec3::V_Down, points );
	EXPECT_EQ( points.corners.size(), 1u );
	EXPECT_FALSE( GetRestingFace( sphereCollider, RigidTransform::V_Identity, points, face ) );

	EXPECT_EQ( FindFeatures( capsuleCollider, RigidTransform::V_Identity, Vec3::V_Down ), std::set<u32>{ 0 } );
	EXPECT_EQ( FindFeatures( capsuleCollider, RigidTransform::V_Identity, Vec3::V_Up ), std::set<u32>{ 1 } );
	GetRestingPoints( capsuleCollider, RigidTransform::V_Identity, Vec3::V_Right, points );
	EXPECT_EQ( points.corners.size(), 2u );
	EXPECT_FALSE( GetRestingFace( capsuleCollider, RigidTransform::V_Identity, points, face ) );
}

TEST( RestingPointsTests, ATriangleRestsOnEitherSide )
{
	const Triangle         triangle( Vec3::V_Zero, Vec3( 0.0f, 0.0f, 1.0f ), Vec3( 1.0f, 0.0f, 0.0f ) );
	const TriangleCollider triangleCollider( triangle );
	for( const Vec3& direction : { triangle.GetNormal(), -triangle.GetNormal() } )
	{
		ShapeFace points;
		ShapeFace face;
		GetRestingPoints( triangleCollider, RigidTransform::V_Identity, direction, points );
		ASSERT_TRUE( GetRestingFace( triangleCollider, RigidTransform::V_Identity, points, face ) );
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
		const HullCollider   hullCollider( new_shared<CollisionHull>( ConvexHull( cloud, 32 ) ) );
		const RigidTransform colliderPose = MakePose( Vec3( 1.0f, 2.0f, 3.0f ), Vec3( i * 31.0f, i * 17.0f, i * 7.0f ) );
		const ConvexHull&    hull         = hullCollider.GetHull()->GetHull();
		for( u32 j = 0; j < hull.GetPlanes().size(); ++j )
		{
			SCOPED_TRACE( testing::Message() << i << " face " << j );
			const Vec3 normal = colliderPose.rotation.Rotate( hull.GetPlanes()[j].normal );
			ShapeFace  points;
			ShapeFace  face;
			GetRestingPoints( hullCollider, colliderPose, normal, points );
			ASSERT_TRUE( GetRestingFace( hullCollider, colliderPose, points, face ) );

			EXPECT_TRUE( IsClose( face.normal, normal, 0.03f ) );

			// Note: Has every corner of the face, and none of the other ones
			const std::vector<u32> corners = hull.GetMesh().GetFaceCorners( j );
			exact += GetFeatures( face ) == std::set<u32>( corners.begin(), corners.end() ) ? 1 : 0;
			++faces;
		}
	}
	EXPECT_GT( faces, 1000u );

	// Note: The other faces are almost flat with the one next to them, less than a millimeter apart
	EXPECT_GT( exact, faces * 95 / 100 );
}

TEST( RestingPointsTests, ACapsuleAlongAnEdgeTouchesAtBothEnds )
{
	// Note: The box stands on an edge, with the other box on its top edge along Z
	const BoxCollider     boxCollider( Vec3( 0.5f, 0.5f, 2.0f ) );
	const CapsuleCollider capsuleCollider( 0.25f, 0.5f );
	const float           top         = sqrtf( 0.5f );
	const RigidTransform  boxPose     = MakePose( Vec3::V_Zero, Vec3( 0.0f, 0.0f, 45.0f ) );
	RigidTransform        capsulePose = MakePose( Vec3( 0.0f, top + 0.24f, 0.0f ), Vec3( 90.0f, 0.0f, 0.0f ) );
	for( const bool bBoxFirst : { false, true } )
	{
		SCOPED_TRACE( bBoxFirst );
		std::vector<ContactManifold> manifolds;
		if( bBoxFirst )
		{
			AddWorldContacts( boxCollider, boxPose, capsuleCollider, capsulePose, manifolds );
		}
		else
		{
			AddWorldContacts( capsuleCollider, capsulePose, boxCollider, boxPose, manifolds );
		}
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

	// Note: When the capsule goes across the edge, they only touch at one point
	capsulePose = MakePose( Vec3( 0.0f, top + 0.24f, 0.0f ), Vec3( 0.0f, 0.0f, 90.0f ) );
	std::vector<ContactManifold> manifolds;
	AddWorldContacts( capsuleCollider, capsulePose, boxCollider, boxPose, manifolds );
	ASSERT_EQ( manifolds.size(), 1u );
	EXPECT_EQ( manifolds[0].pointCount, 1u );
}

TEST( RestingPointsTests, ACylinderRestsRightUnderItsAxis )
{
	std::mt19937                          random( 5 );
	std::uniform_real_distribution<float> angle( -180.0f, 180.0f );
	const BoxCollider                     boxCollider( Vec3( 5.0f, 0.5f, 5.0f ) );
	const CylinderCollider                cylinderCollider( 0.5f, 0.6f );
	for( u32 i = 0; i < 200; ++i )
	{
		SCOPED_TRACE( i );

		// Note: The cylinder lies on the floor, with any turn and roll
		const RigidTransform cylinderPose( Vec3( 0.3f, 0.99f, 0.2f ), GetQuatFromEuler( Vec3( 0.0f, angle( random ), 0.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, 0.0f, 90.0f ) ) * GetQuatFromEuler( Vec3( 0.0f, angle( random ), 0.0f ) ) );
		const Vec3           axis = cylinderPose.rotation.Rotate( Vec3::V_Up );

		for( const bool bBoxFirst : { false, true } )
		{
			std::vector<ContactManifold> manifolds;
			if( bBoxFirst )
			{
				AddWorldContacts( boxCollider, RigidTransform::V_Identity, cylinderCollider, cylinderPose, manifolds );
			}
			else
			{
				AddWorldContacts( cylinderCollider, cylinderPose, boxCollider, RigidTransform::V_Identity, manifolds );
			}
			ASSERT_EQ( manifolds.size(), 1u );
			EXPECT_TRUE( IsClose( manifolds[0].normal, bBoxFirst ? Vec3::V_Up : Vec3::V_Down, 1e-5f ) );
			ASSERT_EQ( manifolds[0].pointCount, 2u );
			for( u32 j = 0; j < 2; ++j )
			{
				const Vec3 offset = manifolds[0].points[j].position - cylinderPose.position;
				EXPECT_NEAR( fabsf( offset.Dot( axis ) ), 0.6f, 1e-3f );
				EXPECT_NEAR( offset.Dot( Cross( axis, Vec3::V_Up ) ), 0.0f, 1e-3f );
				EXPECT_NEAR( manifolds[0].points[j].depth, 0.01f, 1e-4f );
			}
		}
	}
}

TEST( RestingPointsTests, ACylinderStandsOnTheSamePointsOfItsRim )
{
	const CylinderCollider collider( 0.5f, 0.6f );
	RigidTransform         cylinderPose = RigidTransform::V_Identity;
	const auto             findFeatures = [&]( const Vec3& euler ) {
		cylinderPose = MakePose( Vec3::V_Zero, euler );
		return FindFeatures( collider, cylinderPose, Vec3::V_Down );
	};
	const std::set<u32> standing = findFeatures( Vec3::V_Zero );
	EXPECT_GE( standing.size(), 4u );
	EXPECT_LE( standing.size(), 16u );

	// Note: Leaning less than the limit doesn't change the features. The other cap has features of its own
	EXPECT_EQ( findFeatures( Vec3( 0.01f, 0.0f, 0.0f ) ), standing );
	EXPECT_EQ( findFeatures( Vec3( 0.0f, 0.0f, -0.01f ) ), standing );
	for( const u32 feature : findFeatures( Vec3( 180.0f, 0.0f, 0.0f ) ) )
	{
		EXPECT_FALSE( standing.contains( feature ) );
	}

	cylinderPose = RigidTransform::V_Identity;
	ShapeFace points;
	ShapeFace face;
	GetRestingPoints( collider, cylinderPose, Vec3::V_Down, points );
	ASSERT_TRUE( GetRestingFace( collider, cylinderPose, points, face ) );
	EXPECT_TRUE( IsClose( face.normal, Vec3::V_Down, 1e-5f ) );

	// Note: When the cylinder leans it only touches at one point, right under it
	for( int i = 0; i < 40; ++i )
	{
		const Quat lean = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 20.0f ) );
		cylinderPose    = RigidTransform( Vec3::V_Zero, lean * GetQuatFromEuler( Vec3( 0.0f, static_cast<float>( i ) * 9.0f, 0.0f ) ) );
		GetRestingPoints( collider, cylinderPose, Vec3::V_Down, points );
		ASSERT_EQ( points.corners.size(), 1u );
		EXPECT_TRUE( IsClose( points.GetCorner( 0 ), lean.Rotate( Vec3( -0.5f, -0.6f, 0.0f ) ), 1e-3f ) ) << i;
	}
}
