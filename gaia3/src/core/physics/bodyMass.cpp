#include "bodyMass.h"

#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>

float BodyMass::GetInverseMass() const
{
	return type == BodyType::Dynamic ? 1.0f / mass : 0.0f;
}

Vec3 BodyMass::ApplyInertia( const Quat& axes, const Vec3& angularVelocity ) const
{
	return axes.Rotate( axes.Inverse().Rotate( angularVelocity ) * inertia );
}

Vec3 BodyMass::ApplyInverseInertia( const Quat& axes, const Vec3& angularMomentum ) const
{
	if( type != BodyType::Dynamic )
		return Vec3::V_Zero;
	if( HasLockedRotation() )
		return ApplyLockedInverseInertia( axes, angularMomentum );

	const Vec3 local = axes.Inverse().Rotate( angularMomentum );
	return axes.Rotate( Vec3( local.x / inertia.x, local.y / inertia.y, local.z / inertia.z ) );
}

Vec3 BodyMass::RemoveLocked( const Vec3& vector ) const
{
	if( type != BodyType::Dynamic )
		return vector;

	return Vec3( bLockedX ? 0.0f : vector.x, bLockedY ? 0.0f : vector.y, bLockedZ ? 0.0f : vector.z );
}

Vec3 BodyMass::ApplyLockedInverseInertia( const Quat& axes, const Vec3& angularMomentum ) const
{
	// Note: The inertia around the axes of the world, a symmetric matrix by its columns
	Vec3 columns[3];
	for( u32 i = 0; i < 3; ++i )
	{
		Vec3 axis  = Vec3::V_Zero;
		axis[i]    = 1.0f;
		columns[i] = axes.Rotate( axes.Inverse().Rotate( axis ) * inertia );
	}

	// Note: Only the rows and columns of the free axes count, so a locked one turns nothing, whatever the others do. Its own
	// inertia is any that isn't 0
	const float largest    = Max( Max( inertia.x, inertia.y ), inertia.z );
	const bool  bLocked[3] = { bLockedX, bLockedY, bLockedZ };
	for( u32 i = 0; i < 3; ++i )
	{
		for( u32 j = 0; j < 3; ++j )
		{
			if( bLocked[i] || bLocked[j] )
			{
				columns[i][j] = i == j ? largest : 0.0f;
			}
		}
	}

	// Note: Cramer's rule
	const Vec3  momentum    = RemoveLocked( angularMomentum );
	const Vec3  cross       = Cross( columns[1], columns[2] );
	const float determinant = columns[0].Dot( cross );
	return Vec3( momentum.Dot( cross ), momentum.Dot( Cross( columns[2], columns[0] ) ), momentum.Dot( Cross( columns[0], columns[1] ) ) ) / Scalar( determinant );
}
