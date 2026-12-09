#include "vectorTransforms.h"

#include <math/mathHelpers.h>

#include <cmath>

Vec3 GetDirectionFromAngles( float yaw, float pitch )
{
	const float yawRadians   = ToRadians( yaw );
	const float pitchRadians = ToRadians( pitch );
	return Vec3( -sinf( yawRadians ) * cosf( pitchRadians ), sinf( pitchRadians ), -cosf( yawRadians ) * cosf( pitchRadians ) );
}

void GetPerpendicularAxes( const Vec3& axis, Vec3& outX, Vec3& outZ )
{
	// Note: Up unless the axis is nearly up, then X, and an axis too short to point anywhere is up
	const Vec3 y      = NormalizeSafe( axis, Vec3::V_Up );
	const Vec3 helper = fabsf( y.y ) < 0.99f ? Vec3::V_Up : Vec3( 1.0f, 0.0f, 0.0f );
	outX              = Normalize( Cross( helper, y ) );
	outZ              = Cross( outX, y );
}
