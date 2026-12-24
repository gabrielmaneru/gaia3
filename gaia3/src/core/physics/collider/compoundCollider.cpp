#include "compoundCollider.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <cfloat>
#include <utility>

const Collider& CompoundCollider::AddShape( unique<Collider> shape, const RigidTransform& pose, float density )
{
	GAIA_ASSERT( shape != nullptr && !shape->IsSurface() && shape->GetType() != ColliderType::Compound );
	GAIA_ASSERT( density >= 0.0f );
	m_Shapes.push_back( Shape{ std::move( shape ), pose, density } );
	UpdateFlags();
	return *m_Shapes.back().collider;
}

unique<Collider> CompoundCollider::RemoveShape( u32 index )
{
	GAIA_ASSERT( index < GetShapeCount() );
	unique<Collider> shape = std::move( m_Shapes[index].collider );
	m_Shapes.erase( m_Shapes.begin() + index );
	UpdateFlags();
	return shape;
}

void CompoundCollider::SetShapePose( u32 index, const RigidTransform& pose )
{
	GAIA_ASSERT( index < GetShapeCount() );
	m_Shapes[index].pose = pose;
}

void CompoundCollider::SetShapeFlags( u32 index, const CollisionFlags& flags )
{
	GAIA_ASSERT( index < GetShapeCount() );
	m_Shapes[index].collider->SetCollisionFlags( flags );
	UpdateFlags();
}

void CompoundCollider::SetCollisionFlags( const CollisionFlags& flags )
{
	for( const Shape& shape : m_Shapes )
	{
		shape.collider->SetCollisionFlags( flags );
	}
	Collider::SetCollisionFlags( flags );
}

void CompoundCollider::UpdateFlags()
{
	CollisionFlags all;
	all.types   = 0;
	all.resolve = 0;
	all.detect  = 0;
	for( const Shape& shape : m_Shapes )
	{
		const CollisionFlags& flags = shape.collider->GetCollisionFlags();
		all.types |= flags.types;
		all.resolve |= flags.resolve;
		all.detect |= flags.detect;
	}

	// Note: When one shape resolves a type and another detects it, resolve wins
	all.detect &= ~all.resolve;
	Collider::SetCollisionFlags( all );
}

void CompoundCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	outSupport           = SupportPointInfo();
	const Vec3 outward   = NormalizeSafe( direction );
	float      bestReach = -FLT_MAX;
	for( const Shape& shape : m_Shapes )
	{
		if( shape.collider->IsEmpty() )
			continue;

		SupportPointInfo support;
		GetTransformedSupportPoint( *shape.collider, shape.pose, direction, support );
		const Vec3  point = support.point + outward * Scalar( shape.collider->GetRadius() );
		const float reach = point.Dot( outward );
		if( reach > bestReach )
		{
			bestReach  = reach;
			outSupport = { point };
		}
	}
}

bool CompoundCollider::IsEmpty() const
{
	for( const Shape& shape : m_Shapes )
	{
		if( !shape.collider->IsEmpty() )
			return false;
	}
	return true;
}

BoundingBox CompoundCollider::GetBounds() const
{
	BoundingBox bounds;
	for( const Shape& shape : m_Shapes )
	{
		if( !shape.collider->IsEmpty() )
		{
			bounds.Add( shape.collider->GetBounds().Transformed( shape.pose ) );
		}
	}
	if( bounds.IsEmpty() )
	{
		bounds.Add( Vec3::V_Zero );
	}
	return bounds;
}

Vec3 CompoundCollider::GetCentroid() const
{
	return GetMassProperties().centroid;
}

bool CompoundCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	bool  bHit     = false;
	float distance = maxDistance;
	for( const Shape& shape : m_Shapes )
	{
		RayHit hit;
		if( RaycastTransformed( *shape.collider, shape.pose, ray, distance, hit ) )
		{
			bHit     = true;
			distance = hit.distance;
			outHit   = hit;
		}
	}
	return bHit;
}

MassProperties CompoundCollider::GetMassProperties() const
{
	std::vector<u32> all;
	for( u32 i = 0; i < GetShapeCount(); ++i )
	{
		all.push_back( i );
	}
	return GetMassProperties( all );
}

MassProperties CompoundCollider::GetMassProperties( const std::vector<u32>& shapes ) const
{
	std::vector<MassProperties> solids;
	for( const u32 index : shapes )
	{
		const Shape& shape = m_Shapes[index];
		if( shape.collider->IsEmpty() || shape.density == 0.0f )
			continue;

		MassProperties& solid = solids.emplace_back( shape.collider->GetMassProperties() );
		solid.volume *= shape.density;
		solid.centroid = TransformPoint( shape.pose, solid.centroid );
		solid.axes     = shape.pose.rotation * solid.axes;
	}
	if( !solids.empty() )
		return CombineMassProperties( solids );

	MassProperties result;
	result.inertia = Vec3::V_One * Scalar( 0.1f );
	return result;
}

void CompoundCollider::Editor_DebugDraw( const RigidTransform& pose, const Color& color, bool bDepthTest, bool bSolid ) const
{
	for( const Shape& shape : m_Shapes )
	{
		shape.collider->Editor_DebugDraw( pose * shape.pose, color, bDepthTest, bSolid );
	}
}
