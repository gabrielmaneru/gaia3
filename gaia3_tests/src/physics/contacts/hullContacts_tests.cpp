#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/shapes/convexHull.h>
#include <math/topology/box.h>
#include <math/vectorTransforms.h>
#include <physics/contacts/contacts.h>
#include <physics/contacts/meshContacts.h>
#include <physics/shapeQueries.h>
#include <physics/shapes/colliderShape.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <math.h>
#include <random>
#include <set>
#include <vector>

namespace
{
ConvexHull MakeBoxHull( const Vec3& center, const Vec3& halfSize )
{
	std::vector<Vec3> points( BoxTopology::kVertexCount );
	BoxTopology::GetVertices( center - halfSize, center + halfSize, points.data() );
	return ConvexHull( points );
}

// Note: Around its center of mass, which its local pose says where it is
ColliderShape MakeHull( const std::vector<ConvexHull>& pieces )
{
	ColliderShape shape;
	shape.type     = ColliderType::Hull;
	shape.hull     = new_shared<CollisionHull>( pieces );
	shape.center   = shape.hull->GetMass().center;
	shape.rotation = shape.hull->GetMass().axes;
	return shape;
}

ColliderShape MakeShape( ColliderType type, const Vec3& sizes )
{
	if( type == ColliderType::Hull )
		return MakeHull( { MakeBoxHull( Vec3::V_Zero, sizes ) } );

	ColliderShape shape;
	shape.type       = type;
	shape.halfSize   = sizes;
	shape.radius     = sizes.x * 0.7f;
	shape.halfHeight = sizes.y;
	if( type == ColliderType::Mesh )
	{
		// Note: A bent floor of many triangles, so some of its edges stick out and some don't
		constexpr int     kSide = 12;
		std::vector<Vec3> positions;
		std::vector<u32>  indices;
		for( int i = 0; i <= kSide; ++i )
		{
			for( int j = 0; j <= kSide; ++j )
			{
				const float x = ( static_cast<float>( i ) / kSide - 0.5f ) * 4.0f;
				const float z = ( static_cast<float>( j ) / kSide - 0.5f ) * 4.0f;
				positions.push_back( Vec3( x, 0.4f * sinf( x * 2.0f ) * cosf( z ), z ) );
			}
		}
		for( u32 i = 0; i < kSide; ++i )
		{
			for( u32 j = 0; j < kSide; ++j )
			{
				const u32 first = i * ( kSide + 1 ) + j;
				indices.insert( indices.end(), { first, first + 1, first + kSide + 1, first + 1, first + kSide + 2, first + kSide + 1 } );
			}
		}
		shape.mesh = new_shared<CollisionMesh>( positions, indices );
	}
	return shape;
}

class RandomPoses
{
public:
	float MakeUnit() { return m_Unit( m_Random ); }
	Vec3  MakeVector() { return Vec3( MakeUnit(), MakeUnit(), MakeUnit() ); }
	Vec3  MakeSizes() { return Vec3( 0.5f, 0.5f, 0.5f ) + MakeVector() * Scalar( 0.3f ); }

	RigidTransform MakePose( float reach ) { return RigidTransform( MakeVector() * Scalar( reach ), GetQuatFromEuler( MakeVector() * Scalar( 180.0f ) ) ); }

private:
	std::mt19937                          m_Random = std::mt19937( 21 );
	std::uniform_real_distribution<float> m_Unit   = std::uniform_real_distribution<float>( -1.0f, 1.0f );
};

std::vector<ContactManifold> GetContacts( const ColliderShape& first, const RigidTransform& firstPose, const ColliderShape& second, const RigidTransform& secondPose )
{
	std::vector<ContactManifold> manifolds;
	AddContacts( first, firstPose * first.GetLocalPose(), second, secondPose * second.GetLocalPose(), manifolds );
	return manifolds;
}

float GetDepth( const std::vector<ContactManifold>& manifolds )
{
	float depth = 0.0f;
	for( const ContactManifold& manifold : manifolds )
	{
		depth = Max( depth, manifold.GetDepth() );
	}
	return depth;
}

bool HasPoint( const ContactManifold& manifold, const Vec3& position, float tolerance )
{
	return std::any_of( manifold.points, manifold.points + manifold.pointCount, [&]( const ContactPoint& point ) { return IsClose( point.position, position, tolerance ); } );
}
} // namespace

TEST( HullContactsTests, ABoxMadeAsAHullTouchesAsABox )
{
	constexpr float kTolerance = 1e-3f;

	RandomPoses random;
	for( const ColliderType other : { ColliderType::Sphere, ColliderType::Capsule, ColliderType::Box, ColliderType::Hull } )
	{
		SCOPED_TRACE( static_cast<int>( other ) );
		u32 touching = 0;
		u32 compared = 0;
		u32 matching = 0;
		for( u32 i = 0; i < 3000; ++i )
		{
			SCOPED_TRACE( i );
			const Vec3           sizes       = random.MakeSizes();
			const Vec3           otherSizes  = random.MakeSizes();
			const ColliderShape  second      = MakeShape( other, otherSizes );
			const ColliderShape  secondAsBox = other == ColliderType::Hull ? MakeShape( ColliderType::Box, otherSizes ) : second;
			const RigidTransform firstPose   = random.MakePose( 0.7f );
			const RigidTransform secondPose  = random.MakePose( 0.7f );

			const std::vector<ContactManifold> expected = GetContacts( MakeShape( ColliderType::Box, sizes ), firstPose, secondAsBox, secondPose );
			const std::vector<ContactManifold> contacts = GetContacts( MakeShape( ColliderType::Hull, sizes ), firstPose, second, secondPose );
			if( GetDepth( expected ) < kTolerance && GetDepth( contacts ) < kTolerance )
				continue;

			ASSERT_EQ( contacts.size(), expected.size() );
			++touching;

			// Note: SAT can keep a face that is a bit deeper
			const ContactManifold& contact = contacts[0];
			EXPECT_LE( contact.GetDepth(), expected[0].GetDepth() * 1.06f + 0.002f );
			EXPECT_GE( contact.GetDepth(), expected[0].GetDepth() * 0.94f - 0.002f );
			if( !IsClose( contact.normal, expected[0].normal, kTolerance ) || contact.pointCount != expected[0].pointCount )
				continue;

			++compared;
			bool          bMatches = true;
			std::set<u64> features;
			for( u32 j = 0; j < contact.pointCount; ++j )
			{
				bMatches = bMatches && HasPoint( expected[0], contact.points[j].position, 2.0f * kTolerance );
				features.insert( contact.points[j].feature );
			}
			EXPECT_EQ( features.size(), contact.pointCount );
			matching += bMatches ? 1 : 0;
		}
		EXPECT_GT( touching, 1000u );

		// Note: When more than 4 points are as good, which ones stay depends on their order
		EXPECT_GT( compared, touching * 3 / 4 );
		EXPECT_GT( matching, compared * 98 / 100 );
	}
}

TEST( HullContactsTests, ABoxMadeAsAHullTouchesAMeshAsABox )
{
	RandomPoses         random;
	const ColliderShape mesh     = MakeShape( ColliderType::Mesh, Vec3::V_One );
	u32                 touching = 0;
	u32                 same     = 0;
	for( u32 i = 0; i < 6000; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3                         sizes    = random.MakeSizes() * Scalar( 0.6f );
		const RigidTransform               pose     = RigidTransform( Vec3( random.MakeUnit(), 0.5f + random.MakeUnit() * 0.5f, random.MakeUnit() ), random.MakePose( 1.0f ).rotation );
		const std::vector<ContactManifold> expected = GetContacts( MakeShape( ColliderType::Box, sizes ), pose, mesh, RigidTransform::V_Identity );
		const std::vector<ContactManifold> contacts = GetContacts( MakeShape( ColliderType::Hull, sizes ), pose, mesh, RigidTransform::V_Identity );
		// Note: Deeper ones have several ways out that are as good
		const float depth = GetDepth( expected );
		if( depth < 0.002f || depth > 0.05f )
			continue;

		++touching;
		same += contacts.size() == expected.size() && fabsf( GetDepth( contacts ) - GetDepth( expected ) ) < 0.005f ? 1 : 0;
		EXPECT_FALSE( contacts.empty() );
		for( const ContactManifold& manifold : contacts )
		{
			for( u32 j = 0; j < manifold.pointCount; ++j )
			{
				EXPECT_LT( GetMeshTriangle( manifold.points[j] ), 288u );
			}
		}
	}
	EXPECT_GT( touching, 300u );
	EXPECT_GT( same, touching * 9 / 10 ) << touching;
}

TEST( HullContactsTests, EachPieceHasItsOwnContact )
{
	// Note: A table's two legs, over a floor
	const ColliderShape table = MakeHull( { MakeBoxHull( Vec3( -1.0f, 0.5f, 0.0f ), Vec3( 0.2f, 0.5f, 0.2f ) ), MakeBoxHull( Vec3( 1.0f, 0.5f, 0.0f ), Vec3( 0.2f, 0.5f, 0.2f ) ) } );
	const ColliderShape floor = MakeShape( ColliderType::Box, Vec3( 5.0f, 1.0f, 5.0f ) );

	const std::vector<ContactManifold> contacts = GetContacts( table, RigidTransform( Vec3( 0.0f, -0.01f, 0.0f ), Quat::V_Identity ), floor, RigidTransform( Vec3::V_Down, Quat::V_Identity ) );
	ASSERT_EQ( contacts.size(), 2u );
	std::set<u64> features;
	for( const ContactManifold& manifold : contacts )
	{
		EXPECT_EQ( manifold.pointCount, 4u );
		EXPECT_TRUE( IsClose( manifold.normal, Vec3::V_Down, 1e-4f ) );
		EXPECT_NEAR( manifold.GetDepth(), 0.01f, 1e-4f );
		for( const ContactPoint& point : manifold.points )
		{
			features.insert( point.feature );
		}
	}
	EXPECT_EQ( features.size(), 8u );

	// Note: And nothing between the legs
	const ColliderShape ball = MakeShape( ColliderType::Sphere, Vec3::V_One );
	EXPECT_TRUE( GetContacts( table, RigidTransform::V_Identity, ball, RigidTransform( Vec3( 0.0f, 0.5f, 0.0f ), Quat::V_Identity ) ).empty() );
}

TEST( HullContactsTests, ARayHitsABoxMadeAsAHullAsABox )
{
	RandomPoses random;
	u32         hits = 0;
	for( u32 i = 0; i < 3000; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3           sizes = random.MakeSizes();
		const RigidTransform pose  = random.MakePose( 0.5f );
		const ColliderShape  hull  = MakeShape( ColliderType::Hull, sizes );
		const Vec3           start = random.MakeVector() * Scalar( 3.0f );
		const Ray            ray( start, Normalize( random.MakeVector() - start ) );

		RayHit     expected;
		RayHit     hit;
		const bool bExpected = RaycastShape( ray, 3.0f, MakeShape( ColliderType::Box, sizes ), pose, expected );
		ASSERT_EQ( RaycastShape( ray, 3.0f, hull, pose * hull.GetLocalPose(), hit ), bExpected );
		if( bExpected )
		{
			++hits;
			EXPECT_NEAR( hit.distance, expected.distance, 1e-3f );
			EXPECT_TRUE( IsClose( hit.point, expected.point, 1e-3f ) );
			EXPECT_TRUE( IsClose( hit.normal, expected.normal, 1e-3f ) );
		}
	}
	EXPECT_GT( hits, 500u );
}
