#include "convexSolid.h"

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

#include <cfloat>

namespace
{
// Note: A point for the shapes that don't have one
Polytope MakePolytope( const ColliderShape& shape, const RigidTransform& pose )
{
	switch( shape.type )
	{
	case ColliderType::Box:
		return Polytope( shape.GetBox( pose ) );
	case ColliderType::Capsule:
		return Polytope( shape.GetCapsule( pose ).segment );
	case ColliderType::Sphere:
	case ColliderType::Mesh:
	case ColliderType::Hull:
		break;
	}
	return Polytope( Segment( pose.position, pose.position ) );
}
} // namespace

Vec3 ConvexCorners::GetCorner( u32 corner ) const
{
	return TransformPoint( pose, corners[corner] );
}

u32 ConvexCorners::GetFarthest( const Vec3& direction ) const
{
	const Vec3 local    = pose.rotation.Inverse().Rotate( direction );
	u32        farthest = 0;
	float      reach    = -FLT_MAX;
	for( u32 i = 0; i < cornerCount; ++i )
	{
		const float cornerReach = corners[i].Dot( local );
		if( cornerReach > reach )
		{
			farthest = i;
			reach    = cornerReach;
		}
	}
	return farthest;
}

ConvexSolid::ConvexSolid( const Polytope& polytope, float radius )
    : m_Corners{ polytope.vertices, polytope.vertexCount }, m_Radius( radius ), m_Polytope( &polytope )
{
}

ConvexSolid::ConvexSolid( const ConvexHull& hull, const RigidTransform& pose )
    : m_Corners{ hull.GetCorners().data(), hull.GetMesh().GetCornerCount(), pose }, m_Hull( &hull )
{
}

Vec3 ConvexSolid::GetCenter() const
{
	Vec3 sum = Vec3::V_Zero;
	for( u32 i = 0; i < m_Corners.cornerCount; ++i )
	{
		sum += m_Corners.GetCorner( i );
	}
	return sum * Scalar( 1.0f / static_cast<float>( m_Corners.cornerCount ) );
}

BoundingBox ConvexSolid::GetBounds() const
{
	const Vec3  reach( m_Radius, m_Radius, m_Radius );
	BoundingBox bounds;
	for( u32 i = 0; i < m_Corners.cornerCount; ++i )
	{
		bounds.Add( m_Corners.GetCorner( i ) - reach );
		bounds.Add( m_Corners.GetCorner( i ) + reach );
	}
	return bounds;
}

Capsule ConvexSolid::GetCapsule() const
{
	return Capsule( Segment( m_Corners.GetCorner( 0 ), m_Corners.GetCorner( 1 ) ), m_Radius );
}

ShapeFace ConvexSolid::GetFaceToward( const Vec3& direction ) const
{
	const RigidTransform& pose  = m_Corners.pose;
	const Vec3            local = pose.rotation.Inverse().Rotate( direction );

	ShapeFace face;
	if( m_Polytope != nullptr )
	{
		face = MakeShapeFace( *m_Polytope, m_Polytope->GetFaceToward( local ) );
	}
	else
	{
		const std::vector<Plane>& planes = m_Hull->GetPlanes();
		for( u32 i = 1; i < planes.size(); ++i )
		{
			face.index = planes[i].normal.Dot( local ) > planes[face.index].normal.Dot( local ) ? i : face.index;
		}
		face.corners = m_Hull->GetMesh().GetFacePoints( face.index );
		face.normal  = planes[face.index].normal;
	}

	face.normal = TransformDirection( pose, face.normal );
	for( Vec3& corner : face.corners )
	{
		corner = TransformPoint( pose, corner );
	}
	return face;
}

ShapeSolids::ShapeSolids( const ColliderShape& shape, const RigidTransform& pose )
    : m_Hull( shape.type == ColliderType::Hull ? shape.hull.get() : nullptr ), m_Pose( pose ), m_Polytope( MakePolytope( shape, pose ) )
{
	switch( shape.type )
	{
	case ColliderType::Sphere:
	case ColliderType::Capsule:
		m_Radius = shape.radius;
		m_Count  = 1;
		break;
	case ColliderType::Box:
		m_Count = 1;
		break;
	case ColliderType::Mesh:
		break;
	case ColliderType::Hull:
		m_Count = m_Hull != nullptr ? static_cast<u32>( m_Hull->GetPieces().size() ) : 0;
		break;
	}
}

ConvexSolid ShapeSolids::GetSolid( u32 piece ) const
{
	return m_Hull != nullptr ? ConvexSolid( m_Hull->GetPieces()[piece], m_Pose ) : ConvexSolid( m_Polytope, m_Radius );
}
