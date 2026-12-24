#include <core/math/matrix.h>
#include <core/physics/collider/boxCollider.h>
#include <core/physics/contacts/satContacts.h>
#include <satPairs.h>

#include <gtest/gtest.h>

TEST( SatPairsTests, EachPairTouchesInItsNumberOfPoints )
{
	const std::vector<SatPair> pairs = MakeSatPairs();
	ASSERT_EQ( pairs.size(), 5u );
	for( const SatPair& pair : pairs )
	{
		const Polytope first( BoxCollider( pair.firstHalfSize ).GetBox().Transformed( RigidTransform( Vec3::V_Zero, pair.firstRotation ) ) );
		const Polytope second( BoxCollider( pair.secondHalfSize ).GetBox().Transformed( pair.secondPose ) );

		LeastOverlap overlap;
		EXPECT_TRUE( GetLeastOverlapSAT( first, second, overlap ) ) << pair.name;

		ContactManifold manifold;
		const bool      bTouching = GetContact_PolytopePolytope( first, second, manifold );
		EXPECT_EQ( bTouching ? manifold.pointCount : 0, pair.pointCount ) << pair.name;
	}
}
