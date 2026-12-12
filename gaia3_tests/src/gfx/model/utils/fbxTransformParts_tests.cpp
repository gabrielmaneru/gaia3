#include "testHelpers.h"

#include <gfx/model/utils/fbxTransformParts.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

TEST( FbxTransformPartsTests, PartsFollowTheFbxFormula )
{
	// Note: The origin goes round the pivot to 1, -1, then up 2 to 1, 1
	TransformParts parts;
	parts.rotation      = Vec3( 0.0f, 0.0f, 90.0f );
	parts.rotationPivot = Vec3( 1.0f, 0.0f, 0.0f );
	parts.translation   = Vec3( 0.0f, 2.0f, 0.0f );
	EXPECT_TRUE( IsClose( TransformPoint( parts.ToMatrix44(), Vec3::V_Zero ), Vec3( 1.0f, 1.0f, 0.0f ), 1e-5f ) );

	TransformParts scaled;
	scaled.scaling      = Vec3( 2.0f, 2.0f, 2.0f );
	scaled.scalingPivot = Vec3( 1.0f, 0.0f, 0.0f );
	EXPECT_TRUE( IsClose( TransformPoint( scaled.ToMatrix44(), Vec3::V_Zero ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );

	// Note: The pre-rotation turns after the rotation
	TransformParts preRotated;
	preRotated.rotation    = Vec3( 90.0f, 0.0f, 0.0f );
	preRotated.preRotation = Vec3( 0.0f, 0.0f, 90.0f );
	EXPECT_TRUE( IsClose( TransformPoint( preRotated.ToMatrix44(), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -0.0f, 0.0f, 1.0f ), 1e-5f ) );
}

TEST( FbxTransformPartsTests, PartsSetFromATransformPlaceTheNodeThereAndKeepTheirPivots )
{
	TransformParts parts;
	parts.rotationOrder  = EulerOrder::YXZ;
	parts.preRotation    = Vec3( -90.0f, 0.0f, 0.0f );
	parts.postRotation   = Vec3( 0.0f, 30.0f, 0.0f );
	parts.rotationPivot  = Vec3( 1.0f, 2.0f, 3.0f );
	parts.rotationOffset = Vec3( 0.5f, 0.0f, 0.0f );
	parts.scalingPivot   = Vec3( 0.0f, 1.0f, 0.0f );

	const ScaledTransform transform( Vec3( 4.0f, -2.0f, 7.0f ), GetScaledTransformFromMatrix44( GetMatrix44FromEuler( Vec3( 10.0f, 20.0f, 30.0f ), EulerOrder::XYZ ) ).rotation, Vec3( 2.0f, 2.0f, 2.0f ) );
	parts.SetFromTransform( transform );
	EXPECT_TRUE( IsClose( parts.ToMatrix44(), GetMatrix44FromScaledTransform( transform ), 1e-4f ) );
	EXPECT_TRUE( IsClose( parts.preRotation, Vec3( -90.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( parts.rotationPivot, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
}

TEST( FbxTransformPartsTests, LclPropertiesSetTheirPartAndOthersAreIgnored )
{
	TransformParts parts;
	parts.SetPart( "Lcl Translation", Vec3( 1.0f, 2.0f, 3.0f ) );
	parts.SetPart( "Lcl Rotation", Vec3( 0.0f, 45.0f, 0.0f ) );
	parts.SetPart( "Lcl Scaling", Vec3( 2.0f, 2.0f, 2.0f ) );
	parts.SetPart( "Visibility", Vec3( 9.0f, 9.0f, 9.0f ) );
	EXPECT_TRUE( IsClose( parts.translation, Vec3( 1.0f, 2.0f, 3.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( parts.rotation, Vec3( 0.0f, 45.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( parts.scaling, Vec3( 2.0f, 2.0f, 2.0f ), 1e-6f ) );
}

TEST( FbxTransformPartsTests, OnlyPartsWithoutPivotsOffsetsOrExtraRotationsArePlain )
{
	TransformParts parts;
	parts.translation   = Vec3( 1.0f, 0.0f, 0.0f );
	parts.rotation      = Vec3( 10.0f, 0.0f, 0.0f );
	parts.rotationOrder = EulerOrder::ZYX;
	EXPECT_TRUE( parts.IsPlain() );

	TransformParts preRotated  = parts;
	preRotated.preRotation     = Vec3( 0.0f, 0.0f, 90.0f );
	TransformParts pivoted     = parts;
	pivoted.scalingPivot       = Vec3( 0.0f, 1.0f, 0.0f );
	TransformParts offset      = parts;
	offset.rotationOffset      = Vec3( 1.0f, 0.0f, 0.0f );
	EXPECT_FALSE( preRotated.IsPlain() );
	EXPECT_FALSE( pivoted.IsPlain() );
	EXPECT_FALSE( offset.IsPlain() );
}
