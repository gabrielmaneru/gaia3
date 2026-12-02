#pragma once

#include <core/types.h>
#include <math/matrix.h>

Matrix33 LookAt33( const Vec3& forwardDir, const Vec3& upAxis );

// Note: Asserts a positive aspect and near plane, and a far plane beyond the near one
Matrix44 Perspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane );

// Note: The planes are distances along -Z
Matrix44 Orthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane );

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
