#include "quaternionTransforms.h"

#include <core/math/conversions.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

Quat Lerp( const Quat& a, const Quat& b, float t )
{
	// Note: A quaternion and its negation are the same rotation, and the nearer one gives the shorter way
	const Quat to = Dot( a, b ) < 0.0f ? -b : b;
	return Normalize( Quat( a.x + ( to.x - a.x ) * t, a.y + ( to.y - a.y ) * t, a.z + ( to.z - a.z ) * t, a.w + ( to.w - a.w ) * t ) );
}

RigidTransform Lerp( const RigidTransform& a, const RigidTransform& b, float t )
{
	return RigidTransform( Lerp( a.position, b.position, t ), Lerp( a.rotation, b.rotation, t ) );
}

Quat MakeLookAtQuat( const Vec3& forwardDir, const Vec3& upAxis )
{
	const Matrix33 lookAt = MakeLookAtMatrix33( forwardDir, upAxis );
	return GetQuatFromMatrix33( lookAt );
}
