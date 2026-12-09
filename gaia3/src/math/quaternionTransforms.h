#pragma once

#include <math/mathDefines.h>
#include <math/matrix.h>
#include <math/matrixTransforms.h>
#include <math/quaternion.h>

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

Quat LookAtQuat( const Vec3& forwardDir, const Vec3& upAxis );

// Note: Degrees, applied in the order z, then x, then y
Quat QuatFromEuler( const Vec3& degrees );
Vec3 EulerFromQuat( const Quat& rotation );

// Note: Degrees turned in that order, as GetEulerDegrees gives them for a matrix
Vec3 GetEulerDegrees( const Quat& rotation, EulerOrder order );
