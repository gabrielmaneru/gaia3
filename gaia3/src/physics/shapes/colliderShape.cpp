#include "colliderShape.h"

#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>

namespace
{
Vec3 GetBoxInertia( const Vec3& halfSize, float mass )
{
	const Vec3 sq = halfSize * halfSize;
	return Vec3( sq.y + sq.z, sq.x + sq.z, sq.x + sq.y ) * Scalar( mass / 3.0f );
}

// Note: A cylinder and the two halves of a sphere, sharing the mass by their volumes. The halves are moved out to the
// cylinder's ends, where they are harder to turn around X and Z
Vec3 GetCapsuleInertia( float radius, float halfHeight, float mass )
{
	// Note: Both volumes over pi * radius^2
	const float cylinderVolume = 2.0f * halfHeight;
	const float sphereVolume   = 4.0f / 3.0f * radius;

	const float cylinderMass = mass * cylinderVolume / ( cylinderVolume + sphereVolume );
	const float sphereMass   = mass - cylinderMass;
	const float radiusSq     = radius * radius;
	const float halfHeightSq = halfHeight * halfHeight;

	const float along  = cylinderMass * radiusSq * 0.5f + sphereMass * radiusSq * 0.4f;
	const float across = cylinderMass * ( radiusSq * 0.25f + halfHeightSq / 3.0f ) + sphereMass * ( radiusSq * 0.4f + halfHeightSq + radius * halfHeight * 0.75f );
	return Vec3( across, along, across );
}
} // namespace

Sphere ColliderShape::GetSphere( const RigidTransform& pose ) const
{
	return Sphere( pose.position, radius );
}

OrientedBox ColliderShape::GetBox( const RigidTransform& pose ) const
{
	return OrientedBox( pose.position, GetMatrix33FromQuat( pose.rotation ), halfSize );
}

Capsule ColliderShape::GetCapsule( const RigidTransform& pose ) const
{
	const Vec3 end = pose.rotation.Rotate( Vec3( 0.0f, halfHeight, 0.0f ) );
	return Capsule( Segment( pose.position - end, pose.position + end ), radius );
}

Vec3 ColliderShape::GetInertia( float mass ) const
{
	switch( type )
	{
	case ColliderType::Box:
	case ColliderType::Mesh:
		return GetBoxInertia( halfSize, mass );
	case ColliderType::Capsule:
		return GetCapsuleInertia( radius, halfHeight, mass );
	case ColliderType::Hull:
		if( hull != nullptr )
			return hull->GetMass().inertia * Scalar( mass );
		break;
	case ColliderType::Sphere:
		break;
	}

	return Vec3::V_One * Scalar( 0.4f * mass * radius * radius );
}

BoundingBox ColliderShape::GetBounds( const RigidTransform& pose ) const
{
	if( type == ColliderType::Mesh )
	{
		const BoundingBox bounds = mesh != nullptr ? mesh->GetBounds() : BoundingBox();
		return bounds.IsEmpty() ? BoundingBox{ pose.position, pose.position } : bounds.Transformed( GetMatrix44FromScaledTransform( ScaledTransform( pose ) ) );
	}

	if( type == ColliderType::Hull )
	{
		BoundingBox bounds{ pose.position, pose.position };
		if( hull != nullptr )
		{
			for( const ConvexHull& piece : hull->GetPieces() )
			{
				for( const Vec3& corner : piece.GetCorners() )
				{
					bounds.Add( TransformPoint( pose, corner ) );
				}
			}
		}
		return bounds;
	}

	Vec3 reach( radius, radius, radius );
	if( type == ColliderType::Box )
	{
		const OrientedBox box = GetBox( pose );
		reach                 = Vec3( box.GetReach( Vec3::V_Right ), box.GetReach( Vec3::V_Up ), box.GetReach( Vec3::V_Front ) );
	}
	else if( type == ColliderType::Capsule )
	{
		const Vec3 end = pose.rotation.Rotate( Vec3( 0.0f, halfHeight, 0.0f ) );
		reach += Max( end, -end );
	}
	return BoundingBox{ pose.position - reach, pose.position + reach };
}
