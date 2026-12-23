#include <app/editor/editorGizmo.h>
#include <core/math/conversions.h>

#include <gtest/gtest.h>

namespace
{
void ExpectSameRotation( const Quat& actual, const Quat& expected )
{
	EXPECT_FLOAT_EQ( actual.x, expected.x );
	EXPECT_FLOAT_EQ( actual.y, expected.y );
	EXPECT_FLOAT_EQ( actual.z, expected.z );
	EXPECT_FLOAT_EQ( actual.w, expected.w );
}
} // namespace

TEST( EditorGizmoTests, StartsInSelectionAndWorldSpace )
{
	const EditorGizmo gizmo;

	EXPECT_EQ( gizmo.GetMode(), GizmoMode::Selection );
	EXPECT_EQ( gizmo.GetSpace(), GizmoSpace::World );
	EXPECT_FALSE( gizmo.IsInUse() );
}

TEST( EditorGizmoTests, ModeAndSpaceCanChange )
{
	EditorGizmo gizmo( GizmoMode::Translate, GizmoSpace::Local );
	EXPECT_EQ( gizmo.GetMode(), GizmoMode::Translate );
	EXPECT_EQ( gizmo.GetSpace(), GizmoSpace::Local );

	gizmo.SetMode( GizmoMode::Rotate );
	gizmo.SetSpace( GizmoSpace::World );
	EXPECT_EQ( gizmo.GetMode(), GizmoMode::Rotate );
	EXPECT_EQ( gizmo.GetSpace(), GizmoSpace::World );
}

TEST( EditorGizmoTests, SelectionModeLeavesTheTransformAlone )
{
	EditorGizmo           gizmo;
	const ScaledTransform before( Vec3( 1.0f, 2.0f, 3.0f ), Quat(), Vec3( 2.0f, 2.0f, 2.0f ) );
	ScaledTransform       transform = before;

	EXPECT_FALSE( gizmo.Manipulate( Vec2( 0.0f, 0.0f ), Vec2( 100.0f, 100.0f ), Matrix44(), Matrix44(), transform ) );
	EXPECT_EQ( transform.position, before.position );
	EXPECT_EQ( transform.scale, before.scale );
	EXPECT_FALSE( gizmo.IsInUse() );
}
TEST( GizmoMatrixTests, SelectionChangesNothing )
{
	const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ), Vec3( 2.0f, 3.0f, 4.0f ) );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Selection, transform, GetMatrix44FromScaledTransform( ScaledTransform() ) );

	EXPECT_EQ( result.position, transform.position );
	EXPECT_EQ( result.scale, transform.scale );
	ExpectSameRotation( result.rotation, transform.rotation );
}

TEST( GizmoMatrixTests, TranslateOnlyChangesThePosition )
{
	const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ), Vec3( 2.0f, 3.0f, 4.0f ) );

	ScaledTransform moved = transform;
	moved.position        = Vec3( -4.0f, 5.0f, 6.0f );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Translate, transform, GetMatrix44FromScaledTransform( moved ) );

	EXPECT_EQ( result.position, moved.position );
	ExpectSameRotation( result.rotation, transform.rotation );
	EXPECT_EQ( result.scale, transform.scale );
}

TEST( GizmoMatrixTests, RotateOnlyChangesTheRotation )
{
	const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), Quat(), Vec3( 2.0f, 3.0f, 4.0f ) );

	ScaledTransform rotated = transform;
	rotated.rotation        = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Rotate, transform, GetMatrix44FromScaledTransform( rotated ) );

	const Vec3 expected = rotated.rotation.Rotate( Vec3::V_Right );
	const Vec3 actual   = result.rotation.Rotate( Vec3::V_Right );
	EXPECT_NEAR( actual.x, expected.x, 0.001f );
	EXPECT_NEAR( actual.y, expected.y, 0.001f );
	EXPECT_NEAR( actual.z, expected.z, 0.001f );
	EXPECT_EQ( result.position, transform.position );
	EXPECT_EQ( result.scale, transform.scale );
}

TEST( GizmoMatrixTests, RotateKeepsAMirroredEntityUsable )
{
	const ScaledTransform transform( Vec3(), Quat(), Vec3( -2.0f, 1.0f, 1.0f ) );

	ScaledTransform rotated = transform;
	rotated.rotation        = GetQuatFromEuler( Vec3( 0.0f, 90.0f, 0.0f ) );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Rotate, transform, GetMatrix44FromScaledTransform( rotated ) );

	const Vec3 expected = rotated.rotation.Rotate( Vec3::V_Front );
	const Vec3 actual   = result.rotation.Rotate( Vec3::V_Front );
	EXPECT_NEAR( actual.x, expected.x, 0.001f );
	EXPECT_NEAR( actual.y, expected.y, 0.001f );
	EXPECT_NEAR( actual.z, expected.z, 0.001f );
}

TEST( GizmoMatrixTests, RotateKeepsTheRotationOfAZeroScale )
{
	const Quat            rotation = GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) );
	const ScaledTransform transform( Vec3(), rotation, Vec3( 0.0f, 1.0f, 1.0f ) );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Rotate, transform, GetMatrix44FromScaledTransform( ScaledTransform() ) );

	ExpectSameRotation( result.rotation, rotation );
}

TEST( GizmoMatrixTests, ScaleOnlyChangesTheScale )
{
	const ScaledTransform transform( Vec3( 1.0f, 2.0f, 3.0f ), GetQuatFromEuler( Vec3( 10.0f, 20.0f, 30.0f ) ), Vec3( 1.0f, 1.0f, 1.0f ) );

	ScaledTransform scaled = transform;
	scaled.scale           = Vec3( 2.0f, 3.0f, 4.0f );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Scale, transform, GetMatrix44FromScaledTransform( scaled ) );

	EXPECT_NEAR( result.scale.x, 2.0f, 0.001f );
	EXPECT_NEAR( result.scale.y, 3.0f, 0.001f );
	EXPECT_NEAR( result.scale.z, 4.0f, 0.001f );
	EXPECT_EQ( result.position, transform.position );
	ExpectSameRotation( result.rotation, transform.rotation );
}

TEST( GizmoMatrixTests, ScaleKeepsAMirroredAxis )
{
	const ScaledTransform transform( Vec3(), Quat(), Vec3( -1.0f, 1.0f, 1.0f ) );

	ScaledTransform scaled = transform;
	scaled.scale           = Vec3( -3.0f, 1.0f, 1.0f );

	const ScaledTransform result = ApplyGizmoMatrix( GizmoMode::Scale, transform, GetMatrix44FromScaledTransform( scaled ) );

	EXPECT_NEAR( result.scale.x, -3.0f, 0.001f );
}
