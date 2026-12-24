#include <core/gfx/poseBuffer.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/matrixPalette.h>

#include <gtest/gtest.h>

#include <vector>

TEST( MatrixPaletteTests, PosedBoundsHoldEveryBlendOfTheMatrices )
{
	BoundingBox bounds;
	bounds.Add( -Vec3::V_One );
	bounds.Add( Vec3::V_One );

	MatrixPalette pose;
	pose.matrices = std::vector<Matrix44>{ MakeTranslation( Vec3::V_Right * Scalar( 4.0f ) ), GetMatrix44FromEuler( Vec3( 0.0f, 0.0f, 45.0f ), EulerOrder::XYZ ) * MakeScale( Vec3( 2.0f, 1.0f, 1.0f ) ) };

	const BoundingBox posed     = pose.GetPosedBounds( bounds );
	const Vec3        corners[] = { Vec3( -1.0f, -1.0f, -1.0f ), Vec3( 1.0f, -1.0f, 1.0f ), Vec3( -1.0f, 1.0f, 1.0f ), Vec3( 1.0f, 1.0f, -1.0f ), Vec3( 0.3f, -0.7f, 0.2f ) };
	for( const Vec3& corner : corners )
	{
		const Vec3 first  = TransformPoint( pose.matrices[0], corner );
		const Vec3 second = TransformPoint( pose.matrices[1], corner );
		for( float weight = 0.0f; weight <= 1.0f; weight += 0.25f )
		{
			EXPECT_TRUE( posed.Contains( first * Scalar( weight ) + second * Scalar( 1.0f - weight ) ) );
		}
	}
}

TEST( MatrixPaletteTests, AnEmptyPoseHasEmptyBounds )
{
	BoundingBox bounds;
	bounds.Add( Vec3::V_One );

	EXPECT_TRUE( MatrixPalette().GetPosedBounds( bounds ).IsEmpty() );
}

// Note: When it is the identity, the model can be drawn without a skeleton
TEST( MatrixPaletteTests, AtRestItIsTheIdentityUnlessItWasBuiltInAnotherPose )
{
	SkeletonData data;
	data.bones.push_back( BoneData{ "Bone", SkeletonData::kNoParent, ScaledTransform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ), Vec3( 2.0f, 2.0f, 2.0f ) ) } );
	Skeleton skeleton;
	skeleton.SetData( data );

	MatrixPaletteData paletteData;
	paletteData.entries.push_back( { 0, Inverse( skeleton.GetObjectMatrix( 0 ) ) } );
	paletteData.entries.push_back( { MatrixPaletteData::kNoBone, MakeTranslation( Vec3::V_Right ) } );
	MatrixPalette palette;
	paletteData.GetPalette( skeleton, palette );
	ASSERT_EQ( palette.matrices.size(), 2u );
	EXPECT_TRUE( palette.IsIdentity( 1e-5f ) );

	paletteData.entries[0].offset = Matrix44();
	paletteData.GetPalette( skeleton, palette );
	EXPECT_FALSE( palette.IsIdentity( 1e-5f ) );
	EXPECT_TRUE( IsClose( palette.matrices[0], skeleton.GetObjectMatrix( 0 ), 1e-6f ) );
}

TEST( PoseBufferTests, AnEmptyPoseLeavesItEmptyWithoutTheGpu )
{
	PoseBuffer buffer;
	buffer.Upload( MatrixPalette() );
	EXPECT_TRUE( buffer.IsEmpty() );
	EXPECT_EQ( buffer.GetMatrixCount(), 0u );

	// Note: An empty buffer has nothing to bind or free, so this doesn't need the OpenGL context
	buffer.Bind();
	buffer.Destroy();

	const PoseBuffer copy = buffer;
	EXPECT_TRUE( copy.IsEmpty() );
}
