#include "meshCollider.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/physics/collider/triangleCollider.h>
#include <core/physics/shapes/collisionMesh.h>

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

	// Note: Sorted, as the tree gives them in any order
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
	// Note: A box without size would have no inertia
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

void MeshCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid ) const
{
	if( m_Mesh == nullptr )
		return;

	constexpr u32 kMaxTriangles = 20000;
	if( m_Mesh->GetTriangleCount() > kMaxTriangles )
	{
		debugDraw::DrawBox( m_Mesh->GetBounds(), GetMatrix44FromScaledTransform( ScaledTransform( pose ) ), color, bDepthTest, bSolid );
		return;
	}

	for( u32 i = 0; i < m_Mesh->GetTriangleCount(); ++i )
	{
		const Triangle triangle = m_Mesh->GetTriangle( i );
		const Vec3     a        = TransformPoint( pose, triangle.a );
		const Vec3     b        = TransformPoint( pose, triangle.b );
		const Vec3     c        = TransformPoint( pose, triangle.c );
		if( bSolid )
		{
			debugDraw::DrawTriangle( a, b, c, color, bDepthTest );
			continue;
		}
		debugDraw::DrawLine( a, b, color, bDepthTest );
		debugDraw::DrawLine( b, c, color, bDepthTest );
		debugDraw::DrawLine( c, a, color, bDepthTest );
	}
}
