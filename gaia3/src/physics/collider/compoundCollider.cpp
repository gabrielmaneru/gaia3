#include "compoundCollider.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <cfloat>
#include <utility>

namespace
{
// Note: The last one is for all of the shape
constexpr u32 kFeatureBits  = 16;
constexpr u32 kWholeFeature = ( 1u << kFeatureBits ) - 1;
} // namespace

u32 CompoundCollider::MakeShapeFeature( u32 shape, u32 feature ) const
{
	return shape << kFeatureBits | Min( feature, kWholeFeature );
}

u32 CompoundCollider::GetFeatureShape( u32 shapeFeature )
{
	return shapeFeature >> kFeatureBits;
}

const Collider& CompoundCollider::AddShape( unique<Collider> shape, const RigidTransform& pose, float density )
{
	GAIA_ASSERT( shape != nullptr && !shape->IsSurface() && shape->GetType() != ColliderType::Compound );
	GAIA_ASSERT( shape->m_Body == nullptr && shape->m_Handle == kNoHandle );
	GAIA_ASSERT( density >= 0.0f );
	m_Shapes.push_back( Shape{ std::move( shape ), pose, density, {} } );
	UpdateFlags();
	UpdateShapePosesFromCollider();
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
	UpdateShapePosesFromCollider();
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

	// Note: A type that one shape resolves and another detects gets the strongest
	all.detect &= ~all.resolve;
	Collider::SetCollisionFlags( all );
}

void CompoundCollider::UpdateShapePosesFromCollider()
{
	const RigidTransform pose = GetPose();
	for( Shape& shape : m_Shapes )
	{
		shape.collider->SetPose( pose * shape.pose );
		shape.bounds = shape.collider->GetBounds();
	}
}

void CompoundCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	outSupport           = { GetPose().position };
	const Vec3 outward   = NormalizeSafe( direction );
	float      bestReach = -FLT_MAX;
	for( const Shape& shape : m_Shapes )
	{
		if( shape.collider->IsEmpty() )
			continue;

		SupportPointInfo support;
		shape.collider->GetSupportPoint( direction, support );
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
			bounds.Add( shape.bounds );
		}
	}
	if( bounds.IsEmpty() )
	{
		bounds.Add( GetPose().position );
	}
	return bounds;
}

Vec3 CompoundCollider::GetCentroid() const
{
	return TransformPoint( GetPose(), GetMassProperties().centroid );
}

bool CompoundCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	bool  bHit     = false;
	float distance = maxDistance;
	for( const Shape& shape : m_Shapes )
	{
		RayHit hit;
		if( shape.collider->Raycast( ray, distance, hit ) )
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
	std::vector<MassProperties> solids;
	for( const Shape& shape : m_Shapes )
	{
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
