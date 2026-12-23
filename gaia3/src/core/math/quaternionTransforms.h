#pragma once

#include <core/math/mathDefines.h>
#include <core/math/matrix.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternion.h>
#include <core/math/rigidTransform.h>

inline float Dot( const Quat& a, const Quat& b )
{
	return a.Dot( b );
}

// Note: Asserts the length isn't 0
inline Quat Normalize( const Quat& q )
{
	Quat normalized = q;
	normalized.Normalize();
	return normalized;
}

// Note: error when it is too short to have a direction
inline Quat NormalizeSafe( const Quat& q, const Quat& error = Quat::V_Identity )
{
	return q.LengthSq() > eps_12 ? Normalize( q ) : error;
}

// Note: a at 0 and b at 1, the shorter way around. Turns at an uneven speed when they are far apart
Quat           Lerp( const Quat& a, const Quat& b, float t );
RigidTransform Lerp( const RigidTransform& a, const RigidTransform& b, float t );

Quat MakeLookAtQuat( const Vec3& forwardDir, const Vec3& upAxis );
