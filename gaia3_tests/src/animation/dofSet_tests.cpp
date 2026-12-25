#include "testHelpers.h"

#include <core/animation/dofSet.h>

namespace
{
DofSet MakeSet( const std::vector<DofId>& ids )
{
	DofSet set;
	for( const DofId id : ids )
	{
		set.Add( id );
	}
	return set;
}

std::vector<DofId> GetIds( const DofSet& set )
{
	return std::vector<DofId>( set.begin(), set.end() );
}
} // namespace

TEST( DofSetTests, EachDofHasItsOwnNumber )
{
	DofId expected = 0;
	for( u32 bone = 0; bone < 18; ++bone )
	{
		for( const DofKind kind : kDofKinds )
		{
			const DofId id = GetDofId( bone, kind );
			EXPECT_EQ( id, expected++ );
			EXPECT_EQ( GetDofBone( id ), bone );
			EXPECT_EQ( GetDofKind( id ), kind );
		}
	}
}

TEST( DofSetTests, ItHasEachDofOnceAndInOrder )
{
	const DofSet set = MakeSet( { 7, 2, 9, 2, 0, 7 } );
	EXPECT_EQ( GetIds( set ), ( std::vector<DofId>{ 0, 2, 7, 9 } ) );
	EXPECT_EQ( set.GetCount(), 4u );
	EXPECT_TRUE( set.Has( 7 ) );
	EXPECT_FALSE( set.Has( 8 ) );
	EXPECT_FALSE( set.Has( 10 ) );

	const DofSet empty;
	EXPECT_TRUE( empty.IsEmpty() );
	EXPECT_FALSE( empty.Has( 0 ) );
}

TEST( DofSetTests, ABoneAddsItsThreeDofs )
{
	DofSet set = MakeSet( { 7 } );
	set.AddBone( 2 );
	set.AddBone( 0 );
	EXPECT_EQ( GetIds( set ), ( std::vector<DofId>{ 0, 1, 2, 6, 7, 8 } ) );
}

TEST( DofSetTests, UnionAndIntersection )
{
	struct Case
	{
		std::vector<DofId> first;
		std::vector<DofId> second;
		std::vector<DofId> all;
		std::vector<DofId> common;
	};
	const Case cases[] = {
	    { {}, {}, {}, {} },
	    { { 1, 4 }, {}, { 1, 4 }, {} },
	    { { 1, 4 }, { 1, 4 }, { 1, 4 }, { 1, 4 } },
	    { { 1, 4 }, { 0, 9 }, { 0, 1, 4, 9 }, {} },
	    { { 1, 4, 6 }, { 2, 4, 6, 8 }, { 1, 2, 4, 6, 8 }, { 4, 6 } },
	};
	for( const Case& each : cases )
	{
		// Note: The same whichever goes first
		const DofSet first  = MakeSet( each.first );
		const DofSet second = MakeSet( each.second );
		EXPECT_EQ( GetIds( DofSet::GetUnion( first, second ) ), each.all );
		EXPECT_EQ( GetIds( DofSet::GetUnion( second, first ) ), each.all );
		EXPECT_EQ( GetIds( DofSet::GetIntersection( first, second ) ), each.common );
		EXPECT_EQ( GetIds( DofSet::GetIntersection( second, first ) ), each.common );
	}
}
