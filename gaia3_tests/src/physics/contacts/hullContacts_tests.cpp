#include "testContacts.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/topology/box.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/collider/capsuleCollider.h>
#include <core/physics/collider/hullCollider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/collider/sphereCollider.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/contacts/contacts.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>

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

unique<Collider> MakeCollider( ColliderType type, const Vec3& sizes )
{
	if( type == ColliderType::Sphere )
		return new_unique<SphereCollider>( sizes.x * 0.7f );
	if( type == ColliderType::Capsule )
		return new_unique<CapsuleCollider>( sizes.x * 0.7f, sizes.y );
	if( type == ColliderType::Hull )
		return new_unique<HullCollider>( new_shared<CollisionHull>( MakeBoxHull( Vec3::V_Zero, sizes ) ) );
	if( type == ColliderType::Mesh )
	{
		// Note: A bent floor with many triangles, where some of the edges stick out and some don't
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
		return new_unique<MeshCollider>( new_shared<CollisionMesh>( positions, indices ) );
	}
	return new_unique<BoxCollider>( sizes );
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

std::vector<ContactManifold> GetContacts( const unique<Collider>& first, const RigidTransform& firstPose, const unique<Collider>& second, const RigidTransform& secondPose )
{
	std::vector<ContactManifold> manifolds;
	AddWorldContacts( *first, firstPose, *second, secondPose, manifolds );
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
			const Vec3             sizes       = random.MakeSizes();
			const Vec3             otherSizes  = random.MakeSizes();
			const unique<Collider> second      = MakeCollider( other, otherSizes );
			const unique<Collider> secondAsBox = MakeCollider( other == ColliderType::Hull ? ColliderType::Box : other, otherSizes );
			const RigidTransform   firstPose   = random.MakePose( 0.7f );
			const unique<Collider> box         = MakeCollider( ColliderType::Box, sizes );
			const unique<Collider> hull        = MakeCollider( ColliderType::Hull, sizes );
			RigidTransform         secondPose  = random.MakePose( 0.7f );

			std::vector<ContactManifold> expected = GetContacts( box, firstPose, secondAsBox, secondPose );
			std::vector<ContactManifold> contacts = GetContacts( hull, firstPose, second, secondPose );
			if( GetDepth( expected ) < kTolerance && GetDepth( contacts ) < kTolerance )
				continue;

			ASSERT_EQ( contacts.size(), expected.size() );
			++touching;

			// Note: SAT can choose a face that is a bit deeper
			EXPECT_LE( contacts[0].GetDepth(), expected[0].GetDepth() * 1.06f + 0.002f );
			EXPECT_GE( contacts[0].GetDepth(), expected[0].GetDepth() * 0.94f - 0.002f );

			// Note: Moves the hulls to a small overlap, like the one of shapes at rest. With a deep one, SAT also clips faces that aren't aligned
			secondPose.position += expected[0].normal * Scalar( expected[0].GetDepth() - 0.005f );
			expected = GetContacts( box, firstPose, secondAsBox, secondPose );
			contacts = GetContacts( hull, firstPose, second, secondPose );
			ASSERT_EQ( contacts.size(), expected.size() );
			if( expected.empty() )
				continue;

			const ContactManifold& contact = contacts[0];
			if( !IsClose( contact.normal, expected[0].normal, kTolerance ) || contact.pointCount != expected[0].pointCount )
				continue;

			++compared;
			bool                     bMatches = true;
			std::set<ContactFeature> features;
			for( u32 j = 0; j < contact.pointCount; ++j )
			{
				bMatches = bMatches && HasPoint( expected[0], contact.points[j].position, 2.0f * kTolerance );
				features.insert( contact.points[j].feature );
			}
			EXPECT_EQ( features.size(), contact.pointCount );
			matching += bMatches ? 1 : 0;
		}
		EXPECT_GT( touching, 1000u );

		// Note: When more than 4 points are equally good, the ones that are kept depend on their order
		EXPECT_GT( compared, touching * 3 / 4 );
		EXPECT_GT( matching, compared * 98 / 100 );
	}
}

TEST( HullContactsTests, ABoxMadeAsAHullTouchesAMeshAsABox )
{
	RandomPoses            random;
	const unique<Collider> mesh     = MakeCollider( ColliderType::Mesh, Vec3::V_One );
	u32                    touching = 0;
	u32                    same     = 0;
	for( u32 i = 0; i < 6000; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3                         sizes    = random.MakeSizes() * Scalar( 0.6f );
		const RigidTransform               pose     = RigidTransform( Vec3( random.MakeUnit(), 0.5f + random.MakeUnit() * 0.5f, random.MakeUnit() ), random.MakePose( 1.0f ).rotation );
		const std::vector<ContactManifold> expected = GetContacts( MakeCollider( ColliderType::Box, sizes ), pose, mesh, RigidTransform::V_Identity );
		const std::vector<ContactManifold> contacts = GetContacts( MakeCollider( ColliderType::Hull, sizes ), pose, mesh, RigidTransform::V_Identity );
		// Note: Deep overlaps aren't compared, as several directions are equally good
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
				EXPECT_LT( TriangleCollider::GetSurfaceTriangle( manifold.points[j].feature.second ), 288u );
			}
		}
	}
	EXPECT_GT( touching, 250u );
	EXPECT_GT( same, touching * 9 / 10 ) << touching;
}

TEST( HullContactsTests, ARayHitsABoxMadeAsAHullAsABox )
{
	RandomPoses random;
	u32         hits = 0;
	for( u32 i = 0; i < 3000; ++i )
	{
		SCOPED_TRACE( i );
		const Vec3             sizes = random.MakeSizes();
		const RigidTransform   pose  = random.MakePose( 0.5f );
		const unique<Collider> hull  = MakeCollider( ColliderType::Hull, sizes );
		const unique<Collider> box   = MakeCollider( ColliderType::Box, sizes );
		const Vec3             start = random.MakeVector() * Scalar( 3.0f );
		const Ray              ray( start, Normalize( random.MakeVector() - start ) );

		RayHit     expected;
		RayHit     hit;
		const bool bExpected = RaycastTransformed( *box, pose, ray, 3.0f, expected );
		ASSERT_EQ( RaycastTransformed( *hull, pose, ray, 3.0f, hit ), bExpected );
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

// Note: The origin of the hull is far below the mesh, but the whole hull is above it
TEST( HullContactsTests, AHullAwayFromItsOriginTouchesAsACenteredOne )
{
	constexpr float kTolerance = 2e-3f;

	const Vec3       sizes( 0.5f, 0.4f, 0.6f );
	const Vec3       offset( 1.0f, 5.0f, -2.0f );
	unique<Collider> first = new_unique<HullCollider>( new_shared<CollisionHull>( MakeBoxHull( Vec3::V_Zero, sizes ) ) );
	unique<Collider> aside = new_unique<HullCollider>( new_shared<CollisionHull>( MakeBoxHull( offset, sizes ) ) );
	RandomPoses      poses;
	u32              touching = 0;
	for( const ColliderType type : { ColliderType::Mesh, ColliderType::Box, ColliderType::Hull, ColliderType::Sphere } )
	{
		const unique<Collider> other = MakeCollider( type, Vec3( 0.5f, 0.6f, 0.4f ) );
		for( int i = 0; i < 200; ++i )
		{
			SCOPED_TRACE( testing::Message() << static_cast<int>( type ) << " " << i );
			const RigidTransform pose = poses.MakePose( 0.7f );
			const RigidTransform asidePose( pose.position - pose.rotation.Rotate( offset ), pose.rotation );

			const std::vector<ContactManifold> expected = GetContacts( first, pose, other, RigidTransform() );
			const std::vector<ContactManifold> contacts = GetContacts( aside, asidePose, other, RigidTransform() );
			EXPECT_NEAR( GetDepth( contacts ), GetDepth( expected ), kTolerance );
			touching += contacts.empty() ? 0 : 1;
		}
	}
	EXPECT_GT( touching, 400u );
}
