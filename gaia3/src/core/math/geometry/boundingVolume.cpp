#include "boundingVolume.h"

#include <core/math/boundingBox.h>
#include <core/math/geometry/helpers.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

#include <algorithm>
#include <cfloat>
#include <math.h>
#include <random>

namespace
{
Sphere MakeSphere( const Vec3& a, const Vec3& b )
{
	return Sphere( ( a + b ) * Scalar( 0.5f ), a.Distance( b ) * 0.5f );
}

// Note: Moves the far side out to the point and keeps the near side, so it holds the point and the old sphere
void GrowToHold( Sphere& sphere, const Vec3& point )
{
	const float distance = sphere.center.Distance( point );
	if( distance <= sphere.radius )
		return;

	const float radius = ( sphere.radius + distance ) * 0.5f;
	sphere.center += ( point - sphere.center ) * Scalar( ( radius - sphere.radius ) / distance );
	sphere.radius = radius;
}

Sphere GrowToHoldAll( Sphere sphere, const std::vector<Vec3>& points )
{
	for( const Vec3& point : points )
	{
		GrowToHold( sphere, point );
	}
	return sphere;
}

// Note: The lowest and highest point along direction
void GetExtremes( const std::vector<Vec3>& points, const Vec3& direction, Vec3& outLowest, Vec3& outHighest )
{
	float lowest  = FLT_MAX;
	float highest = -FLT_MAX;
	for( const Vec3& point : points )
	{
		const float along = point.Dot( direction );
		if( along < lowest )
		{
			lowest    = along;
			outLowest = point;
		}
		if( along > highest )
		{
			highest    = along;
			outHighest = point;
		}
	}
}

// Note: The box with these axes around the points, measured from origin along each
OrientedBox MeasureAlong( const std::vector<Vec3>& points, const Matrix33& axes, const Vec3& origin )
{
	const Matrix33 toAxes = Transpose( axes );
	BoundingBox    bounds;
	for( const Vec3& point : points )
	{
		bounds.Add( toAxes * ( point - origin ) );
	}
	return OrientedBox( origin + axes * bounds.GetCenter(), axes, bounds.GetSize() * Scalar( 0.5f ) );
}

float GetVolume( const OrientedBox& box )
{
	return box.halfSize.x * box.halfSize.y * box.halfSize.z;
}
} // namespace

Sphere GetSphereBoxCenter( const std::vector<Vec3>& points )
{
	if( points.empty() )
		return Sphere();

	BoundingBox box;
	for( const Vec3& point : points )
	{
		box.Add( point );
	}

	Sphere sphere( box.GetCenter(), 0.0f );
	for( const Vec3& point : points )
	{
		sphere.radius = Max( sphere.radius, sphere.center.Distance( point ) );
	}
	return sphere;
}

Sphere GetSphereRitter( const std::vector<Vec3>& points )
{
	if( points.empty() )
		return Sphere();

	Vec3 a;
	Vec3 b;
	GetExtremes( points, Vec3::V_Right, a, b );
	for( const Vec3& axis : { Vec3::V_Up, Vec3::V_Back } )
	{
		Vec3 lowest;
		Vec3 highest;
		GetExtremes( points, axis, lowest, highest );
		if( lowest.DistanceSq( highest ) > a.DistanceSq( b ) )
		{
			a = lowest;
			b = highest;
		}
	}
	return GrowToHoldAll( MakeSphere( a, b ), points );
}

Sphere GetSpherePrincipalAxis( const std::vector<Vec3>& points )
{
	if( points.empty() )
		return Sphere();

	Matrix33 axes;
	Vec3     spread;
	GetEigenDecomposition( GetCovariance( points, GetMean( points ) ), axes, spread );

	Vec3 lowest;
	Vec3 highest;
	GetExtremes( points, axes[0], lowest, highest );
	return GrowToHoldAll( MakeSphere( lowest, highest ), points );
}

Sphere GetSphereIterative( const std::vector<Vec3>& points )
{
	Sphere best = GetSphereRitter( points );
	if( points.size() < 2 )
		return best;

	// Note: A fixed seed, so the same points always give the same sphere
	std::vector<Vec3> order = points;
	std::mt19937      random( 1 );
	Sphere            sphere = best;
	for( int round = 0; round < 8; ++round )
	{
		sphere.radius *= 0.95f;
		std::shuffle( order.begin(), order.end(), random );
		sphere = GrowToHoldAll( sphere, order );
		if( sphere.radius < best.radius )
		{
			best = sphere;
		}
	}
	return best;
}

OrientedBox GetBoxPrincipalAxis( const std::vector<Vec3>& points )
{
	if( points.empty() )
		return OrientedBox();

	const Vec3 mean = GetMean( points );
	Matrix33   axes;
	Vec3       spread;
	GetEigenDecomposition( GetCovariance( points, mean ), axes, spread );

	OrientedBox box   = MeasureAlong( points, axes, mean );
	OrientedBox world = MeasureAlong( points, Matrix33(), mean );
	if( GetVolume( world ) < GetVolume( box ) )
	{
		box = world;
	}
	SortAxesBySize( box.axes, box.halfSize );
	return box;
}
