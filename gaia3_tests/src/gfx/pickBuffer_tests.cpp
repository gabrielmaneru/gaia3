#include <gfx/pickBuffer.h>

#include <gtest/gtest.h>

#include <vector>

namespace
{
// Note: A square of empty pixels, size by size
std::vector<PickPixel> MakeEmpty( int size )
{
	return std::vector<PickPixel>( static_cast<u64>( size ) * size );
}

PickPixel& At( std::vector<PickPixel>& pixels, int size, int column, int row )
{
	return pixels[static_cast<u64>( row ) * size + column];
}
} // namespace

TEST( PickBufferTests, NothingUnderTheCursorIsAMiss )
{
	const std::vector<PickPixel> pixels = MakeEmpty( 7 );

	PickPixel hit;
	EXPECT_FALSE( PickBuffer::FindNearestHit( pixels, rect{ 7, 7 }, 3, 3, hit ) );
	EXPECT_FALSE( PickBuffer::FindNearestHit( {}, rect{ 0, 0 }, 0, 0, hit ) );
}

TEST( PickBufferTests, ThePixelUnderTheCursorWins )
{
	std::vector<PickPixel> pixels = MakeEmpty( 7 );
	At( pixels, 7, 3, 3 )         = PickPixel{ 2, 40 };
	At( pixels, 7, 3, 4 )         = PickPixel{ 5, 9 };

	PickPixel hit;
	ASSERT_TRUE( PickBuffer::FindNearestHit( pixels, rect{ 7, 7 }, 3, 3, hit ) );
	EXPECT_EQ( hit.object, 2u );
	EXPECT_EQ( hit.triangle, 40u );
}

TEST( PickBufferTests, AThinObjectBesideTheCursorStillCounts )
{
	// Note: A line two pixels to the right and one further away, the nearer one is taken
	std::vector<PickPixel> pixels = MakeEmpty( 7 );
	At( pixels, 7, 5, 3 )         = PickPixel{ 1, 7 };
	At( pixels, 7, 0, 3 )         = PickPixel{ 3, 8 };

	PickPixel hit;
	ASSERT_TRUE( PickBuffer::FindNearestHit( pixels, rect{ 7, 7 }, 3, 3, hit ) );
	EXPECT_EQ( hit.object, 1u );
	EXPECT_EQ( hit.triangle, 7u );
}

TEST( PickBufferTests, TheSquareCanBeCutAtTheImageEdge )
{
	// Note: Clicking at the left edge reads fewer columns, with the centre on the first one
	std::vector<PickPixel> pixels = MakeEmpty( 4 );
	At( pixels, 4, 0, 1 )         = PickPixel{ 6, 0 };

	PickPixel hit;
	ASSERT_TRUE( PickBuffer::FindNearestHit( pixels, rect{ 4, 4 }, 0, 1, hit ) );
	EXPECT_EQ( hit.object, 6u );
}
