#include "meshCollider.h"

#include <math/mathHelpers.h>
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
	outSupport  = SupportPointInfo();
	float reach = -FLT_MAX;
	for( u32 i = 0; m_Mesh != nullptr && i < m_Mesh->GetTriangleCount(); ++i )
	{
		SupportPointInfo corner;
		TriangleCollider( m_Mesh->GetTriangle( i ) ).GetSupportPoint( direction, corner );
		const float cornerReach = corner.point.Dot( direction );
		if( cornerReach > reach )
		{
			outSupport = { corner.point, TriangleCollider::MakeSurfaceFeature( i, corner.feature ) };
			reach      = cornerReach;
		}
	}
}

void MeshCollider::AddTriangles( const BoundingBox& bounds, std::vector<SurfaceTriangle>& outTriangles ) const
{
	if( m_Mesh == nullptr )
		return;

	// Note: The tree gives them in its own order
	std::vector<u32> numbers = m_Mesh->Query( bounds );
	std::sort( numbers.begin(), numbers.end() );

	outTriangles.reserve( outTriangles.size() + numbers.size() );
	for( const u32 number : numbers )
	{
		outTriangles.push_back( m_Mesh->GetSurfaceTriangle( number ) );
	}
}

BoundingBox MeshCollider::GetBounds() const
{
	const BoundingBox bounds = m_Mesh != nullptr ? m_Mesh->GetBounds() : BoundingBox();
	return bounds.IsEmpty() ? BoundingBox{ Vec3::V_Zero, Vec3::V_Zero } : bounds;
}

MassProperties MeshCollider::GetMassProperties() const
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

	auto testTriangleFn = [&]( u32 number, float& distance ) {
		const Triangle triangle = m_Mesh->GetTriangle( number );
		RayHit         hit;
		if( triangle.GetNormal().Dot( ray.direction ) >= 0.0f || !::Raycast( ray, triangle, hit ) || hit.distance > distance )
			return false;

		distance = hit.distance;
		outHit   = hit;
		return true;
	};
	return m_Mesh->Raycast( ray, maxDistance, testTriangleFn );
}
