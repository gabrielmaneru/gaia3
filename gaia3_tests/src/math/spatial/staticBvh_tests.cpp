#include <gtest/gtest.h>

#include "math/spatial/testBvh.h"

#include <core/model/formats/objFile.h>
#include <core/math/conversions.h>
#include <core/math/geometry/intersection.h>
#include <core/math/geometry/raycast.h>
#include <core/math/spatial/staticBvh.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

#include <algorithm>
#include <cfloat>
#include <math.h>
#include <set>
#include <utility>

namespace
{
// Note: A value from -1 to 1, which is always the same for the same i
float GetSample( int i )
{
	return sinf( static_cast<float>( i ) * 12.9898f + 78.233f );
}

Vec3 GetSampleVector( int i )
{
	return Vec3( GetSample( i ), GetSample( i + 1 ), GetSample( i + 2 ) );
}

// Note: Boxes from 0.2 to 0.8 units in size, within 5 units of the origin. Some overlap
std::vector<BoundingBox> MakeBoxes( int count, int seed )
{
	std::vector<BoundingBox> boxes;
	for( int i = 0; i < count; ++i )
	{
		const Vec3  center   = GetSampleVector( seed + i * 7 ) * Scalar( 5.0f );
		const Vec3  halfSize = Vec3( Scalar( 0.25f ) ) + GetSampleVector( seed + i * 7 + 3 ) * Scalar( 0.15f );
		BoundingBox box;
		box.Add( center - halfSize );
		box.Add( center + halfSize );
		boxes.push_back( box );
	}
	return boxes;
}

// Note: From around the boxes to a point between them, so some rays hit and some miss
Ray MakeRay( int i )
{
	const Vec3 origin = GetSampleVector( i * 11 ) * Scalar( 8.0f );
	return Ray( origin, GetSampleVector( i * 11 + 5 ) * Scalar( 4.0f ) - origin );
}

bool Holds( const BoundingBox& outer, const BoundingBox& inner )
{
	return outer.min.x <= inner.min.x && outer.min.y <= inner.min.y && outer.min.z <= inner.min.z && inner.max.x <= outer.max.x
	       && inner.max.y <= outer.max.y && inner.max.z <= outer.max.z;
}

void ExpectValid( const StaticBvh& bvh, const std::vector<BoundingBox>& boxes )
{
	ASSERT_EQ( bvh.GetNodeCount(), 2 * boxes.size() - 1 );
	ASSERT_EQ( bvh.GetParent( bvh.GetRoot() ), StaticBvh::kNoNode );

	std::vector<int> seen( boxes.size(), 0 );
	std::vector<u32> stack = { bvh.GetRoot() };
	while( !stack.empty() )
	{
		const u32 node = stack.back();
		stack.pop_back();
		if( bvh.IsLeaf( node ) )
		{
			ASSERT_LT( bvh.GetHandle( node ), boxes.size() );
			++seen[bvh.GetHandle( node )];
			EXPECT_EQ( bvh.GetHeight( node ), 0u );
			EXPECT_TRUE( Holds( bvh.GetNodeBounds( node ), boxes[bvh.GetHandle( node )] ) );
			continue;
		}
		EXPECT_EQ( bvh.GetHeight( node ), 1 + Max( bvh.GetHeight( bvh.GetChild( node, 0 ) ), bvh.GetHeight( bvh.GetChild( node, 1 ) ) ) );
		for( u32 side = 0; side < 2; ++side )
		{
			EXPECT_EQ( bvh.GetParent( bvh.GetChild( node, side ) ), node );
			EXPECT_TRUE( Holds( bvh.GetNodeBounds( node ), bvh.GetNodeBounds( bvh.GetChild( node, side ) ) ) );
			stack.push_back( bvh.GetChild( node, side ) );
		}
	}
	for( int count : seen )
	{
		EXPECT_EQ( count, 1 );
	}
}

// Note: Also checks that no handle is repeated
std::set<u32> MakeSet( const std::vector<u32>& handles )
{
	const std::set<u32> set( handles.begin(), handles.end() );
	EXPECT_EQ( set.size(), handles.size() );
	return set;
}

} // namespace

TEST( StaticBvhTests, NoItemsGiveAnEmptyTreeAndOneGivesALeaf )
{
	StaticBvh bvh;
	bvh.Build( {} );
	EXPECT_TRUE( bvh.IsEmpty() );
	EXPECT_EQ( bvh.GetRoot(), StaticBvh::kNoNode );
	EXPECT_FALSE( bvh.Raycast( Ray( Vec3::V_Zero, Vec3::V_Right ), FLT_MAX, []( u32, float& ) { return true; } ) );

	const std::vector<BoundingBox> one = MakeBoxes( 1, 0 );
	bvh.Build( one );
	ASSERT_EQ( bvh.GetNodeCount(), 1u );
	EXPECT_TRUE( bvh.IsLeaf( bvh.GetRoot() ) );
	EXPECT_EQ( bvh.GetHandle( bvh.GetRoot() ), 0u );
}

TEST( StaticBvhTests, EveryNodeHoldsItsChildrenAndEveryItemIsInOneLeaf )
{
	const std::vector<BoundingBox> boxes = MakeBoxes( 300, 1 );
	StaticBvh                      bvh;
	bvh.Build( boxes );
	ExpectValid( bvh, boxes );
}

TEST( StaticBvhTests, ItemsWithTheSameCenterStillSplit )
{
	const std::vector<BoundingBox> boxes( 50, MakeBoxes( 1, 2 )[0] );
	StaticBvh                      bvh;
	bvh.Build( boxes );
	ExpectValid( bvh, boxes );
}

TEST( StaticBvhTests, ARayFindsTheNearestItemLikeTestingEveryItem )
{
	const std::vector<BoundingBox> boxes = MakeBoxes( 300, 3 );
	StaticBvh                      bvh;
	bvh.Build( boxes );

	int hits = 0;
	for( int i = 0; i < 200; ++i )
	{
		const Ray ray     = MakeRay( i );
		float     nearest = FLT_MAX;
		for( const BoundingBox& box : boxes )
		{
			RayHit hit;
			if( Raycast( ray, AxisAlignedBox( box ), hit ) )
			{
				nearest = Min( nearest, hit.distance );
			}
		}

		float      found = FLT_MAX;
		BvhStats   stats;
		const bool bHit = bvh.Raycast(
		    ray, FLT_MAX, [&]( u32 handle, float& distance ) {
			    RayHit hit;
			    if( !Raycast( ray, AxisAlignedBox( boxes[handle] ), hit ) || hit.distance >= distance )
				    return false;

			    distance = hit.distance;
			    found    = hit.distance;
			    return true;
		    },
		    &stats );

		ASSERT_EQ( bHit, nearest < FLT_MAX ) << "ray " << i;
		if( bHit )
		{
			++hits;
			EXPECT_NEAR( found, nearest, 1e-4f ) << "ray " << i;
		}
		EXPECT_LT( stats.itemsTested, boxes.size() );
	}
	EXPECT_GT( hits, 50 );
}

TEST( StaticBvhTests, ARayStopsAtItsMaxDistance )
{
	const std::vector<BoundingBox> boxes = MakeBoxes( 100, 4 );
	StaticBvh                      bvh;
	bvh.Build( boxes );

	for( int i = 0; i < 100; ++i )
	{
		const Ray     ray = MakeRay( i );
		std::set<u32> expected;
		for( u32 handle = 0; handle < boxes.size(); ++handle )
		{
			float entry = 0.0f;
			if( TestBvh::RaycastBounds( ray.origin, TestBvh::GetInverseDirection( ray.direction ), boxes[handle], 6.0f, entry ) )
			{
				expected.insert( handle );
			}
		}
		EXPECT_EQ( MakeSet( bvh.RaycastAll( ray, 6.0f ) ), expected ) << "ray " << i;
	}
}

TEST( StaticBvhTests, QueriesFindTheItemsTestingEveryItemFinds )
{
	const std::vector<BoundingBox> boxes = MakeBoxes( 300, 5 );
	StaticBvh                      bvh;
	bvh.Build( boxes );

	for( int i = 0; i < 30; ++i )
	{
		const Vec3           center = GetSampleVector( i * 13 ) * Scalar( 5.0f );
		const AxisAlignedBox box( center, Vec3( 1.0f, 0.5f, 2.0f ) );
		const Sphere         sphere( center, 1.5f );
		const Frustum        frustum = Frustum( MakePerspective( ToRadians( 60.0f ), 1.5f, 0.5f, 6.0f ) ).Transformed( MakeTranslation( center ) * GetMatrix44FromEuler( GetSampleVector( i * 13 + 4 ) * Scalar( 180.0f ), EulerOrder::XYZ ) );

		std::set<u32> inBox;
		std::set<u32> inSphere;
		std::set<u32> inFrustum;
		for( u32 handle = 0; handle < boxes.size(); ++handle )
		{
			const AxisAlignedBox item( boxes[handle] );
			if( Intersects( box, item ) )
				inBox.insert( handle );
			if( Intersects( sphere, item ) )
				inSphere.insert( handle );
			if( GetFrustumSide( frustum, item ) != FrustumSide::Outside )
				inFrustum.insert( handle );
		}

		EXPECT_EQ( MakeSet( bvh.Query( box ) ), inBox ) << "query " << i;
		EXPECT_EQ( MakeSet( bvh.Query( sphere ) ), inSphere ) << "query " << i;
		EXPECT_EQ( MakeSet( bvh.Query( frustum ) ), inFrustum ) << "query " << i;
	}
}

TEST( StaticBvhTests, PairsAreTheOverlappingBoxesEachOnce )
{
	const std::vector<BoundingBox> boxes  = MakeBoxes( 200, 6 );
	const std::vector<BoundingBox> others = MakeBoxes( 150, 7 );
	StaticBvh                      bvh;
	StaticBvh                      otherBvh;
	bvh.Build( boxes );
	otherBvh.Build( others );

	std::set<std::pair<u32, u32>> within;
	std::set<std::pair<u32, u32>> between;
	for( u32 a = 0; a < boxes.size(); ++a )
	{
		for( u32 b = a + 1; b < boxes.size(); ++b )
		{
			if( TestBvh::BoundsOverlap( boxes[a], boxes[b] ) )
				within.insert( { a, b } );
		}
		for( u32 b = 0; b < others.size(); ++b )
		{
			if( TestBvh::BoundsOverlap( boxes[a], others[b] ) )
				between.insert( { a, b } );
		}
	}
	ASSERT_GT( within.size(), 10u );
	ASSERT_GT( between.size(), 10u );

	std::set<std::pair<u32, u32>> found;
	for( const auto& [a, b] : bvh.GetPairs() )
	{
		EXPECT_TRUE( found.insert( { Min( a, b ), Max( a, b ) } ).second );
	}
	EXPECT_EQ( found, within );

	found.clear();
	for( const auto& pair : bvh.GetPairs( otherBvh ) )
	{
		EXPECT_TRUE( found.insert( pair ).second );
	}
	EXPECT_EQ( found, between );
}

TEST( StaticBvhTests, AMeshsTreeFindsTheSameTriangleAsTestingEveryOne )
{
	// Note: A sphere of radius 1
	ModelDefinition definition;
	ModelDrawData   mesh;
	EXPECT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/sphere.obj", definition, mesh ) );
	for( Vec3& position : mesh.positions )
	{
		position = position * Scalar( 2.0f );
	}

	std::vector<BoundingBox> triangles;
	for( u64 i = 0; i + 2 < mesh.indices.size(); i += 3 )
	{
		BoundingBox box;
		box.Add( mesh.positions[mesh.indices[i]] );
		box.Add( mesh.positions[mesh.indices[i + 1]] );
		box.Add( mesh.positions[mesh.indices[i + 2]] );
		triangles.push_back( box );
	}
	StaticBvh bvh;
	bvh.Build( triangles );

	for( int i = 0; i < 100; ++i )
	{
		const Vec3 origin = GetSampleVector( i * 11 ) * Scalar( 3.0f );
		const Ray  ray( origin, GetSampleVector( i * 11 + 5 ) - origin );

		RayHit     expected;
		u32        expectedTriangle = 0;
		const bool bExpected        = Raycast( ray, mesh.positions, mesh.indices, expected, expectedTriangle );

		RayHit     found;
		const bool bFound = bvh.Raycast( ray, FLT_MAX, [&]( u32 triangle, float& distance ) {
			const Triangle shape( mesh.positions[mesh.indices[triangle * 3]], mesh.positions[mesh.indices[triangle * 3 + 1]], mesh.positions[mesh.indices[triangle * 3 + 2]] );
			RayHit         hit;
			if( !Raycast( ray, shape, hit ) || hit.distance >= distance )
				return false;

			distance = hit.distance;
			found    = hit;
			return true;
		} );

		ASSERT_EQ( bFound, bExpected ) << "ray " << i;
		if( bFound )
		{
			EXPECT_NEAR( found.distance, expected.distance, 1e-5f ) << "ray " << i;
		}
	}
}
