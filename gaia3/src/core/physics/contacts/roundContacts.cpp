#include "roundContacts.h"

#include <core/math/geometry/closestPoint.h>
#include <core/math/mathHelpers.h>
#include <core/math/vectorTransforms.h>

#include <math.h>

namespace
{
Vec3 GetPerpendicular( const Vec3& direction )
{
	Vec3 x;
	Vec3 z;
	GetPerpendicularAxes( direction, x, z );
	return x;
}
} // namespace

bool GetContact_SphereSphere( const Sphere& first, const Sphere& second, ContactManifold& outManifold, float margin )
{
	outManifold        = ContactManifold();
	const Vec3  offset = second.center - first.center;
	const float reach  = first.radius + second.radius + margin;
	if( offset.LengthSq() > reach * reach )
		return false;

	// Note: When both centers are the same, any direction works
	outManifold.normal = NormalizeSafe( offset, Vec3::V_Up );
	outManifold.AddPoint( first.center + outManifold.normal * Scalar( first.radius ), second.center - outManifold.normal * Scalar( second.radius ), ContactFeature() );
	return true;
}

bool GetContact_CapsuleCapsule( const Capsule& first, const Capsule& second, ContactManifold& outManifold, float margin )
{
	outManifold = ContactManifold();

	Vec3 onFirst;
	Vec3 onSecond;
	GetClosestPoints( first.segment, second.segment, onFirst, onSecond );
	const float distance = onFirst.Distance( onSecond );
	if( distance > first.radius + second.radius + margin )
		return false;

	const Vec3 firstAlong  = NormalizeSafe( first.segment.b - first.segment.a );
	const Vec3 secondAlong = NormalizeSafe( second.segment.b - second.segment.a );
	const Vec3 across      = Cross( firstAlong, secondAlong );
	const Vec3 along       = firstAlong != Vec3::V_Zero ? firstAlong : secondAlong;

	// Note: Two points closer than this don't give a reliable direction
	constexpr float kMinDistance = 1e-4f;
	if( distance > kMinDistance )
	{
		outManifold.normal = Normalize( onSecond - onFirst );
	}
	else if( along != Vec3::V_Zero )
	{
		// Note: The middles cross, so the normal goes across both
		outManifold.normal = NormalizeSafe( across, GetPerpendicular( along ) );
	}

	// Note: Parallel capsules touch along a line, so they get a point at each end of it
	constexpr float kParallelSin = 0.05f;
	const bool      bBothLong    = firstAlong != Vec3::V_Zero && secondAlong != Vec3::V_Zero;
	if( bBothLong && across.LengthSq() < kParallelSin * kParallelSin )
	{
		const float length = first.segment.GetLength();
		const float a      = Clamp( ( second.segment.a - first.segment.a ).Dot( firstAlong ), 0.0f, length );
		const float b      = Clamp( ( second.segment.b - first.segment.a ).Dot( firstAlong ), 0.0f, length );
		if( Max( a, b ) - Min( a, b ) > first.radius * 0.01f )
		{
			const float ends[2] = { Min( a, b ), Max( a, b ) };
			for( u32 end = 0; end < 2; ++end )
			{
				const Vec3 inFirst       = first.segment.a + firstAlong * Scalar( ends[end] );
				const Vec3 inSecond      = GetClosestPoint( second.segment, inFirst );
				const Vec3 firstSurface  = inFirst + outManifold.normal * Scalar( first.radius );
				const Vec3 secondSurface = inSecond - outManifold.normal * Scalar( second.radius );
				if( ( firstSurface - secondSurface ).Dot( outManifold.normal ) >= -margin )
				{
					outManifold.AddPoint( firstSurface, secondSurface, { end, ContactFeature::kWhole } );
				}
			}
		}
	}

	if( outManifold.pointCount == 0 )
	{
		outManifold.AddPoint( onFirst + outManifold.normal * Scalar( first.radius ), onSecond - outManifold.normal * Scalar( second.radius ), ContactFeature() );
	}
	return true;
}

bool GetContact_CylinderSphere( const Cylinder& cylinder, const Sphere& sphere, ContactManifold& outManifold, float margin )
{
	outManifold            = ContactManifold();
	const Vec3  center     = cylinder.segment.GetPoint( 0.5f );
	const Vec3  along      = NormalizeSafe( cylinder.segment.b - cylinder.segment.a, Vec3::V_Up );
	const float halfHeight = cylinder.segment.GetLength() * 0.5f;
	const float height     = ( sphere.center - center ).Dot( along );
	const Vec3  fromAxis   = sphere.center - center - along * Scalar( height );
	const float across     = fromAxis.Length();
	const Vec3  outward    = NormalizeSafe( fromAxis, GetPerpendicular( along ) );
	Vec3        onCylinder = center + along * Scalar( Clamp( height, -halfHeight, halfHeight ) ) + outward * Scalar( Min( across, cylinder.radius ) );
	const float distance   = onCylinder.Distance( sphere.center );
	if( distance > sphere.radius + margin )
		return false;

	// Note: Two points closer than this don't give a reliable direction
	constexpr float kMinDistance = 1e-4f;
	if( distance > kMinDistance )
	{
		outManifold.normal = Normalize( sphere.center - onCylinder );
	}
	else if( halfHeight - fabsf( height ) < cylinder.radius - across )
	{
		outManifold.normal = height < 0.0f ? -along : along;
		onCylinder += outManifold.normal * Scalar( halfHeight - fabsf( height ) );
	}
	else
	{
		outManifold.normal = outward;
		onCylinder += outward * Scalar( cylinder.radius - across );
	}
	outManifold.AddPoint( onCylinder, sphere.center - outManifold.normal * Scalar( sphere.radius ), ContactFeature() );
	return true;
}
