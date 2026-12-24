#pragma once

#include <core/math/matrix.h>
#include <core/math/quaternion.h>
#include <core/math/scaledTransform.h>
#include <core/math/vector.h>
#include <core/system/types.h>

// Conversions between types, named GetXFromY. The functions that build a type from parameters are named MakeX and are in the type's own
// *Transforms.h

// Note: A negative determinant flips the X scale
ScaledTransform GetScaledTransformFromMatrix44( const Matrix44& matrix );
Matrix44        GetMatrix44FromScaledTransform( const ScaledTransform& transform );

// Note: The matrix should be a rotation. The quaternion comes back normalized
Quat     GetQuatFromMatrix33( const Matrix33& m );
Matrix33 GetMatrix33FromQuat( const Quat& rotation );

// Note: Named in the order the turns are applied: XYZ turns around X, then Y, then Z
enum class EulerOrder : u8
{
	XYZ,
	XZY,
	YZX,
	YXZ,
	ZXY,
	ZYX
};

// Note: Euler angles are in degrees around each axis. The engine uses ZXY, and files and tools can use others. When the middle turn is a
// quarter turn, the first angle comes back as 0 and the last one has the whole turn
Quat     GetQuatFromEuler( const Vec3& degrees, EulerOrder order = EulerOrder::ZXY );
Vec3     GetEulerFromQuat( const Quat& rotation, EulerOrder order = EulerOrder::ZXY );
Matrix44 GetMatrix44FromEuler( const Vec3& degrees, EulerOrder order = EulerOrder::ZXY );
Vec3     GetEulerFromMatrix44( const Matrix44& rotation, EulerOrder order = EulerOrder::ZXY );

// Note: Turns around the vector by its length in radians, like an angular velocity multiplied by a time
Quat GetQuatFromRotationVector( const Vec3& radians );
