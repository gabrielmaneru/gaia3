#pragma once

#include <core/types.h>
#include <math/matrix.h>
#include <math/quaternion.h>
#include <math/transform.h>

Matrix33 LookAt33( const Vec3& forwardDir, const Vec3& upAxis );

Matrix44 MakeTranslation( const Vec3& translation );
Matrix44 MakeRotation( const Quat& rotation );
Matrix44 MakeScale( const Vec3& scale );

// Note: A point moves with the matrix's translation, a direction doesn't
Vec3 TransformPoint( const Matrix44& matrix, const Vec3& point );
Vec3 TransformDirection( const Matrix44& matrix, const Vec3& direction );
Vec3 TransformPoint( const Transform& transform, const Vec3& point );
Vec3 TransformDirection( const Transform& transform, const Vec3& direction );

// Note: Asserts a positive aspect and near plane, and a far plane beyond the near one
Matrix44 Perspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane );

// Note: The planes are distances along -Z
Matrix44 Orthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane );

// Note: An orthographic projection keeps w, a perspective one takes it from depth
bool IsOrthographic( const Matrix44& projection );

// Note: A transform made in the world, seen from inside space, space's inverse times transform times space
Matrix44 TransformInSpace( const Matrix44& transform, const Matrix44& space );

// Note: The axis turned around first comes first, XYZ turns around X, then Y, then Z
enum class EulerOrder : u8
{
	XYZ,
	XZY,
	YZX,
	YXZ,
	ZXY,
	ZYX
};

// Note: Degrees
Matrix44 MakeEulerRotation( const Vec3& degrees, EulerOrder order );

// Note: Degrees. Where the middle turn is a quarter, the first angle is 0 and the last takes the whole turn
Vec3 GetEulerDegrees( const Matrix44& rotation, EulerOrder order );
