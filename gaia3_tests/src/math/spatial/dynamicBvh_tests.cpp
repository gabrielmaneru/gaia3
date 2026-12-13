#include <gtest/gtest.h>

#include "math/spatial/testBvh.h"

#include <math/spatial/dynamicBvh.h>
#include <math/spatial/staticBvh.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

#include <cfloat>
#include <math.h>
#include <set>
#include <utility>

namespace
{
// Note: Spread values from -1 to 1, the same for the same i
float GetSample( int i )
{
	return sinf( static_cast<float>( i ) * 12.9898f + 78.233f );
}

Vec3 GetSampleVector( int i )
{
	return Vec3( GetSample( i ), GetSample( i + 1 ), GetSample( i + 2 ) );
}

BoundingBox MakeBox( const Vec3& center, float halfSize )
{
	BoundingBox box;
	box.Add( center - Vec3( Scalar( halfSize ) ) );
	box.Add( center + Vec3( Scalar( halfSize ) ) );
	return box;
}

bool Holds( const BoundingBox& outer, const BoundingBox& inner )
{
	return outer.min.x <= inner.min.x && outer.min.y <= inner.min.y && outer.min.z <= inner.min.z && inner.max.x <= outer.max.x
	       && inner.max.y <= outer.max.y && inner.max.z <= outer.max.z;
}

// Note: Parents and children point at each other, heights and boxes match the children, and the leaves are the
// expected ones, each once
void ExpectValid( const DynamicBvh& bvh, const std::set<u32>& leaves )
{
	ASSERT_EQ( bvh.GetLeafCount(), leaves.size() );
	if( leaves.empty() )
	{
		EXPECT_EQ( bvh.GetRoot(), DynamicBvh::kNoNode );
		return;
	}
	ASSERT_EQ( bvh.GetParent( bvh.GetRoot() ), DynamicBvh::kNoNode );

	std::set<u32>    seen;
	std::vector<u32> stack = { bvh.GetRoot() };
	while( !stack.empty() )
	{
		const u32 node = stack.back();
		stack.pop_back();
		if( bvh.IsLeaf( node ) )
		{
			EXPECT_EQ( bvh.GetHeight( node ), 0u );
			EXPECT_TRUE( seen.insert( node ).second );
			continue;
		}

		const u32 first  = bvh.GetChild( node, 0 );
		const u32 second = bvh.GetChild( node, 1 );
		ASSERT_EQ( bvh.GetParent( first ), node );
		ASSERT_EQ( bvh.GetParent( second ), node );
		EXPECT_EQ( bvh.GetHeight( node ), 1 + Max( bvh.GetHeight( first ), bvh.GetHeight( second ) ) );
		EXPECT_TRUE( Holds( bvh.GetNodeBounds( node ), bvh.GetNodeBounds( first ) ) );
		EXPECT_TRUE( Holds( bvh.GetNodeBounds( node ), bvh.GetNodeBounds( second ) ) );
		stack.push_back( first );
		stack.push_back( second );
	}
	EXPECT_EQ( seen, leaves );
}

} // namespace

TEST( DynamicBvhTests, AnItemsBoxIsFattenedByTheMargin )
{
	DynamicBvh bvh( 0.25f );
	const u32  leaf = bvh.Add( MakeBox( Vec3( 1.0f, 2.0f, 3.0f ), 0.5f ), 7 );
	EXPECT_EQ( bvh.GetRoot(), leaf );
	EXPECT_EQ( bvh.GetHandle( leaf ), 7u );
	EXPECT_TRUE( IsClose( bvh.GetNodeBounds( leaf ).min, Vec3( 0.25f, 1.25f, 2.25f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( bvh.GetNodeBounds( leaf ).max, Vec3( 1.75f, 2.75f, 3.75f ), 1e-6f ) );
}

TEST( DynamicBvhTests, AddingAndRemovingKeepsTheTreeWhole )
{
	DynamicBvh    bvh;
	std::set<u32> leaves;
	for( int i = 0; i < 300; ++i )
	{
		leaves.insert( bvh.Add( MakeBox( GetSampleVector( i * 7 ) * Scalar( 5.0f ), 0.3f ), static_cast<u32>( i ) ) );
	}
	ExpectValid( bvh, leaves );

	// Note: Every third one out, then new ones in, reusing the freed nodes
	for( auto it = leaves.begin(); it != leaves.end(); )
	{
		if( *it % 3 == 0 )
		{
			bvh.Remove( *it );
			it = leaves.erase( it );
		}
		else
		{
			++it;
		}
	}
	ExpectValid( bvh, leaves );
	for( int i = 300; i < 400; ++i )
	{
		leaves.insert( bvh.Add( MakeBox( GetSampleVector( i * 7 ) * Scalar( 5.0f ), 0.3f ), static_cast<u32>( i ) ) );
	}
	ExpectValid( bvh, leaves );

	for( u32 leaf : leaves )
	{
		bvh.Remove( leaf );
	}
	ExpectValid( bvh, {} );
}

TEST( DynamicBvhTests, ItemsAddedInALineStayBalanced )
{
	// Note: Without rotations each new item would go one level deeper
	DynamicBvh    bvh;
	std::set<u32> leaves;
	for( int i = 0; i < 1024; ++i )
	{
		leaves.insert( bvh.Add( MakeBox( Vec3( static_cast<float>( i ), 0.0f, 0.0f ), 0.4f ), static_cast<u32>( i ) ) );
	}
	ExpectValid( bvh, leaves );
	EXPECT_LE( bvh.GetHeight( bvh.GetRoot() ), 20u );
}

TEST( DynamicBvhTests, ASmallMoveKeepsTheLeafAndALargeOneReinsertsIt )
{
	DynamicBvh bvh( 0.2f );
	const u32  leaf = bvh.Add( MakeBox( Vec3::V_Zero, 0.5f ), 0 );
	bvh.Add( MakeBox( Vec3( 3.0f, 0.0f, 0.0f ), 0.5f ), 1 );

	const BoundingBox fat = bvh.GetNodeBounds( leaf );
	EXPECT_FALSE( bvh.Move( leaf, MakeBox( Vec3( 0.1f, 0.0f, 0.0f ), 0.5f ), Vec3( 0.1f, 0.0f, 0.0f ) ) );
	EXPECT_TRUE( IsClose( bvh.GetNodeBounds( leaf ).min, fat.min, 0.0f ) );

	// Note: Twice the move ahead on the side it went, the margin on the others
	EXPECT_TRUE( bvh.Move( leaf, MakeBox( Vec3( 1.0f, 0.0f, 0.0f ), 0.5f ), Vec3( 1.0f, 0.0f, 0.0f ) ) );
	EXPECT_TRUE( IsClose( bvh.GetNodeBounds( leaf ).min, Vec3( 0.3f, -0.7f, -0.7f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( bvh.GetNodeBounds( leaf ).max, Vec3( 3.7f, 0.7f, 0.7f ), 1e-6f ) );
}

TEST( DynamicBvhTests, QueriesAfterManyMovesFindWhatTestingEveryFatBoxFinds )
{
	DynamicBvh        bvh;
	std::vector<u32>  leaves;
	std::vector<Vec3> centers;
	for( int i = 0; i < 200; ++i )
	{
		centers.push_back( GetSampleVector( i * 7 ) * Scalar( 5.0f ) );
		leaves.push_back( bvh.Add( MakeBox( centers.back(), 0.3f ), static_cast<u32>( i ) ) );
	}

	// Note: Each item drifts a little every step, now and then far enough to be reinserted
	int reinserted = 0;
	for( int step = 0; step < 20; ++step )
	{
		for( u32 i = 0; i < leaves.size(); ++i )
		{
			const Vec3 move = GetSampleVector( step * 1000 + static_cast<int>( i ) * 3 ) * Scalar( 0.15f );
			centers[i] += move;
			reinserted += bvh.Move( leaves[i], MakeBox( centers[i], 0.3f ), move ) ? 1 : 0;
		}
	}
	EXPECT_GT( reinserted, 50 );
	ExpectValid( bvh, std::set<u32>( leaves.begin(), leaves.end() ) );

	for( int i = 0; i < 20; ++i )
	{
		const Sphere  sphere( GetSampleVector( i * 13 ) * Scalar( 5.0f ), 1.5f );
		std::set<u32> expected;
		for( u32 leaf : leaves )
		{
			EXPECT_TRUE( Holds( bvh.GetNodeBounds( leaf ), MakeBox( centers[bvh.GetHandle( leaf )], 0.3f ) ) );
			if( Intersects( sphere, AxisAlignedBox( bvh.GetNodeBounds( leaf ) ) ) )
				expected.insert( bvh.GetHandle( leaf ) );
		}

		std::set<u32> found;
		bvh.Query( sphere, [&]( u32 handle ) { EXPECT_TRUE( found.insert( handle ).second ); } );
		EXPECT_EQ( found, expected ) << "query " << i;
	}
}

TEST( DynamicBvhTests, PairsWithAStaticTreeAreTheOverlappingBoxes )
{
	DynamicBvh               bvh;
	std::vector<u32>         leaves;
	std::vector<BoundingBox> walls;
	for( int i = 0; i < 100; ++i )
	{
		leaves.push_back( bvh.Add( MakeBox( GetSampleVector( i * 7 ) * Scalar( 4.0f ), 0.3f ), static_cast<u32>( i ) ) );
		walls.push_back( MakeBox( GetSampleVector( i * 7 + 500 ) * Scalar( 4.0f ), 0.5f ) );
	}
	StaticBvh level;
	level.Build( walls );

	std::set<std::pair<u32, u32>> expected;
	for( u32 leaf : leaves )
	{
		for( u32 wall = 0; wall < walls.size(); ++wall )
		{
			if( TestBvh::BoundsOverlap( bvh.GetNodeBounds( leaf ), walls[wall] ) )
				expected.insert( { bvh.GetHandle( leaf ), wall } );
		}
	}
	ASSERT_GT( expected.size(), 5u );

	std::set<std::pair<u32, u32>> found;
	bvh.GetPairs( level, [&]( u32 item, u32 wall ) { EXPECT_TRUE( found.insert( { item, wall } ).second ); } );
	EXPECT_EQ( found, expected );
}

TEST( DynamicBvhTests, ABoxCastFindsTheFirstBoxItsBoxReaches )
{
	std::vector<BoundingBox> boxes;
	DynamicBvh               bvh( 0.0f );
	for( int i = 0; i < 200; ++i )
	{
		boxes.push_back( MakeBox( GetSampleVector( i * 3 ) * Scalar( 10.0f ), 0.5f + 0.3f * GetSample( i + 900 ) ) );
		bvh.Add( boxes.back(), static_cast<u32>( i ) );
	}

	u32 hitCount = 0;
	for( int i = 0; i < 200; ++i )
	{
		const Ray  ray( GetSampleVector( i * 5 + 2000 ) * Scalar( 10.0f ), GetSampleVector( i * 7 + 4000 ) );
		const Vec3 halfSize( 0.3f, 0.6f, 0.2f );
		auto       testBoxFn = [&]( u32 box, float& distance ) {
			float entry = 0.0f;
			if( !TestBvh::RaycastBounds( ray.origin, TestBvh::GetInverseDirection( ray.direction ), BoundingBox{ boxes[box].min - halfSize, boxes[box].max + halfSize }, distance, entry ) )
				return false;

			distance = entry;
			return true;
		};

		float expected  = 8.0f;
		bool  bExpected = false;
		for( u32 box = 0; box < boxes.size(); ++box )
		{
			bExpected = testBoxFn( box, expected ) || bExpected;
		}

		float nearest = 8.0f;
		ASSERT_EQ( bvh.BoxCast( ray, halfSize, 8.0f, [&]( u32 box, float& distance ) {
			const bool bHit = testBoxFn( box, distance );
			nearest         = distance;
			return bHit;
		} ),
		           bExpected );
		if( bExpected )
		{
			++hitCount;
			EXPECT_FLOAT_EQ( nearest, expected );
		}
	}
	EXPECT_GT( hitCount, 100u );
}
