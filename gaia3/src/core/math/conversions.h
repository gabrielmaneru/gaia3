#pragma once

#include <core/math/matrix.h>
#include <core/math/quaternion.h>
#include <core/math/scaledTransform.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// The same position, rotation or scale as another type, GetXFromY. Building one from parameters is a MakeX in the
// type's own *Transforms.h

// Note: A negative determinant flips the X scale
ScaledTransform GetScaledTransformFromMatrix44( const Matrix44& matrix );
Matrix44        GetMatrix44FromScaledTransform( const ScaledTransform& transform );

// Note: The matrix should be a rotation, the quaternion comes back normalized
Quat     GetQuatFromMatrix33( const Matrix33& m );
Matrix33 GetMatrix33FromQuat( const Quat& rotation );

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

// Note: Euler angles are degrees around each axis, ZXY unless a file or a tool uses another order. Where the middle
// turn is a quarter, the first angle comes back 0 and the last takes the whole turn
Quat     GetQuatFromEuler( const Vec3& degrees, EulerOrder order = EulerOrder::ZXY );
Vec3     GetEulerFromQuat( const Quat& rotation, EulerOrder order = EulerOrder::ZXY );
Matrix44 GetMatrix44FromEuler( const Vec3& degrees, EulerOrder order = EulerOrder::ZXY );
Vec3     GetEulerFromMatrix44( const Matrix44& rotation, EulerOrder order = EulerOrder::ZXY );

// Note: Turns around the vector by its length, in radians, like an angular velocity times its time
Quat GetQuatFromRotationVector( const Vec3& radians );
