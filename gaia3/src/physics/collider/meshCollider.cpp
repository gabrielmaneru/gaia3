#include "meshCollider.h"

#include <math/conversions.h>
#include <math/geometry/intersection.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <physics/collider/triangleCollider.h>
#include <physics/shapes/collisionMesh.h>

#include <algorithm>
#include <cfloat>
#include <utility>

MeshCollider::MeshCollider( shared<const CollisionMesh> mesh )
    : m_Mesh( std::move( mesh ) )
{
}

void MeshCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	const RigidTransform pose  = GetPose();
	const Vec3           local = pose.rotation.Inverse().Rotate( direction );
	SupportPointInfo     farthest;
	float                reach = -FLT_MAX;
	for( u32 i = 0; m_Mesh != nullptr && i < m_Mesh->GetTriangleCount(); ++i )
	{
		SupportPointInfo corner;
		TriangleCollider( m_Mesh->GetTriangle( i ) ).GetSupportPoint( local, corner );
		const float cornerReach = corner.point.Dot( local );
		if( cornerReach > reach )
		{
			farthest = { corner.point, TriangleCollider::MakeSurfaceFeature( i, corner.feature ) };
			reach    = cornerReach;
		}
	}
	outSupport = { TransformPoint( pose, farthest.point ), farthest.feature };
}

void MeshCollider::AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const
{
	if( m_Mesh == nullptr )
		return;

	// Note: The tree is in the mesh's space, and gives them in its own order
	const RigidTransform pose        = GetPose();
	const BoundingBox    localBounds = bounds.Transformed( GetMatrix44FromScaledTransform( ScaledTransform( Inverse( pose ) ) ) );
	std::vector<u32>     numbers     = m_Mesh->Query( localBounds );
	std::sort( numbers.begin(), numbers.end() );

	const Matrix44 toWorld = GetMatrix44FromScaledTransform( ScaledTransform( pose ) );
	outTriangles.reserve( outTriangles.size() + numbers.size() );
	for( const u32 number : numbers )
	{
		SurfaceTriangle added = m_Mesh->GetSurfaceTriangle( number );
		added.triangle        = added.triangle.Transformed( toWorld );

		// Note: The bounds grow when they turn, so some are out of the real ones
		const Vec3 least = Min( added.triangle.a, Min( added.triangle.b, added.triangle.c ) );
		const Vec3 most  = Max( added.triangle.a, Max( added.triangle.b, added.triangle.c ) );
		if( Intersects( AxisAlignedBox( BoundingBox{ least, most } ), AxisAlignedBox( bounds ) ) )
		{
			outTriangles.push_back( added );
		}
	}
}

BoundingBox MeshCollider::GetBounds() const
{
	const RigidTransform pose   = GetPose();
	const BoundingBox    bounds = m_Mesh != nullptr ? m_Mesh->GetBounds() : BoundingBox();
	return bounds.IsEmpty() ? BoundingBox{ pose.position, pose.position } : bounds.Transformed( GetMatrix44FromScaledTransform( ScaledTransform( pose ) ) );
}

MassProperties MeshCollider::GetShapeMassProperties() const
{
	// Note: One of no size has no inertia
	constexpr float kMinSize = 0.001f;

	const Vec3 size = m_Mesh != nullptr ? m_Mesh->GetBounds().GetSize() : Vec3::V_One;
	return GetBoxMassProperties( Max( size * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) ) );
}

bool MeshCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	if( m_Mesh == nullptr )
		return false;

	const RigidTransform pose    = GetPose();
	const RigidTransform toLocal = Inverse( pose );
	const Ray            localRay( TransformPoint( toLocal, ray.origin ), TransformDirection( toLocal, ray.direction ) );

	auto testTriangleFn = [&]( u32 number, float& distance ) {
		const Triangle triangle = m_Mesh->GetTriangle( number );
		RayHit         hit;
		if( triangle.GetNormal().Dot( localRay.direction ) >= 0.0f || !::Raycast( localRay, triangle, hit ) || hit.distance > distance )
			return false;

		distance = hit.distance;
		outHit   = hit;
		return true;
	};
	if( !m_Mesh->Raycast( localRay, maxDistance, testTriangleFn ) )
		return false;

	outHit.point  = TransformPoint( pose, outHit.point );
	outHit.normal = TransformDirection( pose, outHit.normal );
	return true;
}
