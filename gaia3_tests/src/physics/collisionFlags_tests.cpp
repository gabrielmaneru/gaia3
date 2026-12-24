#include <core/physics/collisionFlags.h>

#include <gtest/gtest.h>

namespace
{
constexpr u32 kFirst  = 1u << 31;
constexpr u32 kSecond = 1u << 2;

CollisionFlags MakeFlags( u32 types, u32 resolve, u32 detect = 0 )
{
	CollisionFlags flags;
	flags.types   = types;
	flags.resolve = resolve;
	flags.detect  = detect;
	return flags;
}
} // namespace

TEST( CollisionFlagsTests, EverythingResolvesByDefault )
{
	EXPECT_EQ( CollisionFlags().GetResponse( CollisionFlags() ), CollisionResponse::Resolve );
	EXPECT_EQ( CollisionFlags().GetResponse( MakeFlags( kFirst, CollisionFlags::kAll ) ), CollisionResponse::Resolve );
}

TEST( CollisionFlagsTests, TheWeakerResponseOfTheTwoCounts )
{
	constexpr CollisionResponse kResponses[] = { CollisionResponse::Ignore, CollisionResponse::Detect, CollisionResponse::Resolve };
	for( CollisionResponse firstResponse : kResponses )
	{
		for( CollisionResponse secondResponse : kResponses )
		{
			// Note: What each one does with other types doesn't matter
			CollisionFlags first  = MakeFlags( kFirst, kFirst );
			CollisionFlags second = MakeFlags( kSecond, kSecond );
			first.SetResponse( kSecond, firstResponse );
			second.SetResponse( kFirst, secondResponse );

			const CollisionResponse expected = firstResponse < secondResponse ? firstResponse : secondResponse;
			EXPECT_EQ( first.GetResponse( second ), expected );
			EXPECT_EQ( second.GetResponse( first ), expected );
		}
	}
}

TEST( CollisionFlagsTests, OneWithSeveralTypesGetsTheStrongestAndWithNoneIsIgnored )
{
	const CollisionFlags other = MakeFlags( 1, kSecond, kFirst );
	EXPECT_EQ( other.GetResponse( MakeFlags( kFirst, 1 ) ), CollisionResponse::Detect );
	EXPECT_EQ( other.GetResponse( MakeFlags( kFirst | kSecond, 1 ) ), CollisionResponse::Resolve );
	EXPECT_EQ( other.GetResponse( MakeFlags( 0, 1 ) ), CollisionResponse::Ignore );
}

TEST( CollisionFlagsTests, SettingAResponseOnlyChangesThoseTypes )
{
	CollisionFlags flags = MakeFlags( 1, 0b0011, 0b1100 );
	flags.SetResponse( 0b0110, CollisionResponse::Detect );
	EXPECT_EQ( flags.resolve, 0b0001u );
	EXPECT_EQ( flags.detect, 0b1110u );
	flags.SetResponse( 0b1010, CollisionResponse::Resolve );
	EXPECT_EQ( flags.resolve, 0b1011u );
	EXPECT_EQ( flags.detect, 0b0100u );
	flags.SetResponse( 0b0101, CollisionResponse::Ignore );
	EXPECT_EQ( flags.resolve, 0b1010u );
	EXPECT_EQ( flags.detect, 0u );
	EXPECT_EQ( flags.types, 1u );
}
