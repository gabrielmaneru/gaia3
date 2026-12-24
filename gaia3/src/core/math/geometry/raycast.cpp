#include "raycast.h"

#include <core/math/geometry/closestPoint.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

#include <cfloat>
#include <math.h>
#include <utility>

namespace
{
bool HitAtOrigin( const Ray& ray, RayHit& outHit )
{
	outHit.distance = 0.0f;
	outHit.point    = ray.origin;
	outHit.normal   = -ray.direction;
	return true;
}

// Note: In the box's own space. The ray is inside the box from its last entry through a pair of faces to its first exit. A zero normal
// means that it starts inside
bool RaycastSlabs( const Vec3& origin, const Vec3& direction, const Vec3& min, const Vec3& max, float& outDistance, Vec3& outNormal )
{
	float enter     = 0.0f;
	float exit      = FLT_MAX;
	int   enterAxis = -1;
	for( int axis = 0; axis < 3; ++axis )
	{
		if( direction[axis] == 0.0f )
		{
			if( origin[axis] < min[axis] || origin[axis] > max[axis] )
				return false;
			continue;
		}

		float nearer  = ( min[axis] - origin[axis] ) / direction[axis];
		float farther = ( max[axis] - origin[axis] ) / direction[axis];
		if( nearer > farther )
		{
			std::swap( nearer, farther );
		}
		if( nearer >= enter )
		{
			enter     = nearer;
			enterAxis = axis;
		}
		exit = Min( exit, farther );
		if( enter > exit )
			return false;
	}

	outDistance = enter;
	outNormal   = Vec3::V_Zero;
	if( enterAxis >= 0 )
	{
		outNormal[enterAxis] = direction[enterAxis] > 0.0f ? -1.0f : 1.0f;
	}
	return true;
}

// Note: Only finds where the ray enters the round side from outside, between both ends
bool RaycastSide( const Ray& ray, const Segment& segment, float radius, float& outDistance )
{
	// Note: The squared distance from the axis at t is a t^2 + 2 b t + c, scaled by the squared length of the axis. The ray enters where that
	// equals the squared radius
	const Vec3  axis   = segment.b - segment.a;
	const Vec3  offset = ray.origin - segment.a;
	const float axisSq = axis.LengthSq();
	const float onAxis = offset.Dot( axis );
	const float along  = ray.direction.Dot( axis );

	const float a = axisSq - along * along;
	const float b = axisSq * offset.Dot( ray.direction ) - onAxis * along;
	const float c = axisSq * ( offset.LengthSq() - radius * radius ) - onAxis * onAxis;
	if( a <= eps_12 * axisSq )
		return false;

	const float discriminant = b * b - a * c;
	if( discriminant < 0.0f )
		return false;

	const float t      = ( -b - sqrtf( discriminant ) ) / a;
	const float atAxis = onAxis + t * along;
	if( t < 0.0f || atAxis < 0.0f || atAxis > axisSq )
		return false;

	outDistance = t;
	return true;
}
} // namespace

bool Raycast( const Ray& ray, const Plane& plane, RayHit& outHit )
{
	const float facing = plane.normal.Dot( ray.direction );
	if( fabsf( facing ) <= eps_12 )
		return false;

	const float t = -plane.GetSignedDistance( ray.origin ) / facing;
	if( t < 0.0f )
		return false;

	outHit.distance = t;
	outHit.point    = ray.GetPoint( t );
	outHit.normal   = facing < 0.0f ? plane.normal : -plane.normal;
	return true;
}

bool Raycast( const Ray& ray, const Sphere& sphere, RayHit& outHit )
{
	// Note: Solves |offset + t direction|^2 = radius^2, where b is half of the middle term
	const Vec3  offset = ray.origin - sphere.center;
	const float b      = offset.Dot( ray.direction );
	const float c      = offset.LengthSq() - sphere.radius * sphere.radius;
	if( c <= 0.0f )
		return HitAtOrigin( ray, outHit );
	if( b > 0.0f )
		return false;

	const float discriminant = b * b - c;
	if( discriminant < 0.0f )
		return false;

	outHit.distance = -b - sqrtf( discriminant );
	outHit.point    = ray.GetPoint( outHit.distance );
	outHit.normal   = NormalizeSafe( outHit.point - sphere.center, -ray.direction );
	return true;
}

bool Raycast( const Ray& ray, const AxisAlignedBox& box, RayHit& outHit )
{
	float distance = 0.0f;
	Vec3  normal;
	if( !RaycastSlabs( ray.origin, ray.direction, box.GetMin(), box.GetMax(), distance, normal ) )
		return false;
	if( normal.IsZero() )
		return HitAtOrigin( ray, outHit );

	outHit.distance = distance;
	outHit.point    = ray.GetPoint( distance );
	outHit.normal   = normal;
	return true;
}

bool Raycast( const Ray& ray, const OrientedBox& box, RayHit& outHit )
{
	// Note: The distance along the ray is the same in the box's space, as it isn't scaled
	const Matrix33 toBox    = Transpose( box.axes );
	float          distance = 0.0f;
	Vec3           normal;
	if( !RaycastSlabs( toBox * ( ray.origin - box.center ), toBox * ray.direction, -box.halfSize, box.halfSize, distance, normal ) )
		return false;
	if( normal.IsZero() )
		return HitAtOrigin( ray, outHit );

	outHit.distance = distance;
	outHit.point    = ray.GetPoint( distance );
	outHit.normal   = box.axes * normal;
	return true;
}

bool Raycast( const Ray& ray, const Capsule& capsule, RayHit& outHit )
{
	const Segment& segment = capsule.segment;
	if( GetClosestPoint( segment, ray.origin ).DistanceSq( ray.origin ) <= capsule.radius * capsule.radius )
		return HitAtOrigin( ray, outHit );

	// Note: The flat ends of the side are inside the spheres, so the ray always meets a sphere before them
	bool bHit = false;
	for( const Vec3& end : { segment.a, segment.b } )
	{
		RayHit hit;
		if( Raycast( ray, Sphere( end, capsule.radius ), hit ) && ( !bHit || hit.distance < outHit.distance ) )
		{
			outHit = hit;
			bHit   = true;
		}
	}

	float distance = 0.0f;
	if( RaycastSide( ray, segment, capsule.radius, distance ) && ( !bHit || distance < outHit.distance ) )
	{
		outHit.distance = distance;
		outHit.point    = ray.GetPoint( distance );
		outHit.normal   = NormalizeSafe( outHit.point - GetClosestPoint( segment, outHit.point ), -ray.direction );
		bHit            = true;
	}
	return bHit;
}

bool Raycast( const Ray& ray, const Cylinder& cylinder, RayHit& outHit )
{
	const Vec3& bottom   = cylinder.segment.a;
	const Vec3  along    = NormalizeSafe( cylinder.segment.b - bottom, Vec3::V_Up );
	const float height   = cylinder.segment.GetLength();
	const float radiusSq = cylinder.radius * cylinder.radius;
	const auto  getAxis  = [&]( const Vec3& point ) { return bottom + along * Scalar( ( point - bottom ).Dot( along ) ); };

	const float startHeight = ( ray.origin - bottom ).Dot( along );
	const bool  bBetween    = startHeight >= 0.0f && startHeight <= height;
	if( bBetween && ray.origin.DistanceSq( getAxis( ray.origin ) ) <= radiusSq )
		return HitAtOrigin( ray, outHit );

	// Note: A ray that starts past an end can only enter through that cap or through the side
	if( !bBetween )
	{
		const bool  bTop = startHeight > height;
		const Plane cap  = Plane::FromPointAndNormal( bTop ? cylinder.segment.b : bottom, bTop ? along : -along );
		RayHit      hit;
		if( Raycast( ray, cap, hit ) && hit.point.DistanceSq( getAxis( hit.point ) ) <= radiusSq )
		{
			outHit = hit;
			return true;
		}
	}

	float distance = 0.0f;
	if( !RaycastSide( ray, cylinder.segment, cylinder.radius, distance ) )
		return false;

	outHit.distance = distance;
	outHit.point    = ray.GetPoint( distance );
	outHit.normal   = NormalizeSafe( outHit.point - getAxis( outHit.point ), -ray.direction );
	return true;
}

bool Raycast( const Ray& ray, const Triangle& triangle, RayHit& outHit )
{
	// Note: Solves origin + t direction = a + u ab + v ac with Cramer's rule. The determinants are triple products
	const Vec3  ab          = triangle.b - triangle.a;
	const Vec3  ac          = triangle.c - triangle.a;
	const Vec3  across      = Cross( ray.direction, ac );
	const float determinant = ab.Dot( across );
	if( fabsf( determinant ) <= eps_12 )
		return false;

	const Vec3  offset = ray.origin - triangle.a;
	const float u      = offset.Dot( across ) / determinant;
	if( u < 0.0f || u > 1.0f )
		return false;

	const Vec3  up = Cross( offset, ab );
	const float v  = ray.direction.Dot( up ) / determinant;
	if( v < 0.0f || u + v > 1.0f )
		return false;

	const float t = ac.Dot( up ) / determinant;
	if( t < 0.0f )
		return false;

	const Vec3 normal = Normalize( Cross( ab, ac ) );
	outHit.distance   = t;
	outHit.point      = ray.GetPoint( t );
	outHit.normal     = normal.Dot( ray.direction ) > 0.0f ? -normal : normal;
	return true;
}

bool Raycast( const Ray& ray, const std::vector<Vec3>& positions, const std::vector<u32>& indices, RayHit& outHit, u32& outTriangle )
{
	bool bHit = false;
	for( u64 i = 0; i + 2 < indices.size(); i += 3 )
	{
		RayHit hit;
		if( Raycast( ray, Triangle( positions[indices[i]], positions[indices[i + 1]], positions[indices[i + 2]] ), hit ) && ( !bHit || hit.distance < outHit.distance ) )
		{
			outHit      = hit;
			outTriangle = static_cast<u32>( i / 3 );
			bHit        = true;
		}
	}
	return bHit;
}

bool MakeScreenRay( const Matrix44& viewProjection, const Vec2& pixel, const Vec2& size, Ray& outRay )
{
	if( !viewProjection.IsInvertible() || size.x <= 0.0f || size.y <= 0.0f )
		return false;

	// Note: Takes the pixel back from the near and far planes to the world
	const Matrix44 unproject = Inverse( viewProjection );
	const float    x         = pixel.x / size.x * 2.0f - 1.0f;
	const float    y         = 1.0f - pixel.y / size.y * 2.0f;
	const Vec4     nearPoint = unproject * Vec4( x, y, -1.0f, 1.0f );
	const Vec4     farPoint  = unproject * Vec4( x, y, 1.0f, 1.0f );
	const Vec3     origin    = Vec3( nearPoint ) * Scalar( 1.0f / nearPoint.w );
	const Vec3     direction = Vec3( farPoint ) * Scalar( 1.0f / farPoint.w ) - origin;
	if( direction.LengthSq() <= eps_12 )
		return false;

	outRay = Ray( origin, direction );
	return true;
}
