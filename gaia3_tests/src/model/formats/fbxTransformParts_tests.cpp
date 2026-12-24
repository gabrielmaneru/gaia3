#include "testHelpers.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/formats/fbxTransformParts.h>

TEST( FbxTransformPartsTests, PartsFollowTheFbxFormula )
{
	// Note: The rotation around the pivot takes the origin to 1, -1, and the translation takes it 2 up to 1, 1
	TransformParts parts;
	parts.rotation      = Vec3( 0.0f, 0.0f, 90.0f );
	parts.rotationPivot = Vec3( 1.0f, 0.0f, 0.0f );
	parts.translation   = Vec3( 0.0f, 2.0f, 0.0f );
	EXPECT_TRUE( IsClose( TransformPoint( parts.ToMatrix44(), Vec3::V_Zero ), Vec3( 1.0f, 1.0f, 0.0f ), 1e-5f ) );

	TransformParts scaled;
	scaled.scaling      = Vec3( 2.0f, 2.0f, 2.0f );
	scaled.scalingPivot = Vec3( 1.0f, 0.0f, 0.0f );
	EXPECT_TRUE( IsClose( TransformPoint( scaled.ToMatrix44(), Vec3::V_Zero ), Vec3( -1.0f, 0.0f, 0.0f ), 1e-5f ) );

	// Note: The pre-rotation is applied after the rotation
	TransformParts preRotated;
	preRotated.rotation    = Vec3( 90.0f, 0.0f, 0.0f );
	preRotated.preRotation = Vec3( 0.0f, 0.0f, 90.0f );
	EXPECT_TRUE( IsClose( TransformPoint( preRotated.ToMatrix44(), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -0.0f, 0.0f, 1.0f ), 1e-5f ) );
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

	TransformParts preRotated = parts;
	preRotated.preRotation    = Vec3( 0.0f, 0.0f, 90.0f );
	TransformParts pivoted    = parts;
	pivoted.scalingPivot      = Vec3( 0.0f, 1.0f, 0.0f );
	TransformParts offset     = parts;
	offset.rotationOffset     = Vec3( 1.0f, 0.0f, 0.0f );
	EXPECT_FALSE( preRotated.IsPlain() );
	EXPECT_FALSE( pivoted.IsPlain() );
	EXPECT_FALSE( offset.IsPlain() );
}
