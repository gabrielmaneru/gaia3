#include "cylinderCollider.h"

#include <math/mathDefines.h>
#include <math/mathHelpers.h>

#include <math.h>

void CylinderCollider::GetSupportPoint( const Vec3& direction, SupportPointInfo& outSupport ) const
{
	constexpr int   kRimPoints = 16;
	constexpr float kRimAngle  = 2.0f * kPi / kRimPoints;

	// Note: The sine of about 6 degrees, more than GetRestingPoints tilts it
	constexpr float kStraightSin = 0.1f;

	const RigidTransform pose   = GetPose();
	const Vec3           local  = pose.rotation.Inverse().Rotate( direction );
	const float          across = sqrtf( local.x * local.x + local.z * local.z );
	const float          length = local.Length();
	const u32            end    = local.y > 0.0f ? 1 : 0;

	Vec3 outward = across > 0.0f ? Vec3( local.x / across, 0.0f, local.z / across ) : Vec3::V_Right;
	u32  feature = end;
	if( fabsf( local.y ) > kStraightSin * length )
	{
		const int nearest = static_cast<int>( lroundf( atan2f( outward.z, outward.x ) / kRimAngle ) );
		feature           = 2 + end * kRimPoints + static_cast<u32>( ( nearest + kRimPoints ) % kRimPoints );

		// Note: Standing on a cap, the farthest point would go around its rim with the least turn. These ones stay
		if( across < kStraightSin * length )
		{
			const float angle = static_cast<float>( nearest ) * kRimAngle;
			outward           = Vec3( cosf( angle ), 0.0f, sinf( angle ) );
		}
	}

	const Vec3 point = outward * Scalar( m_Radius ) + Vec3( 0.0f, end == 1 ? m_HalfHeight : -m_HalfHeight, 0.0f );
	outSupport       = { pose.position + pose.rotation.Rotate( point ), feature };
}

BoundingBox CylinderCollider::GetBounds() const
{
	const RigidTransform pose  = GetPose();
	const Vec3           along = pose.rotation.Rotate( Vec3::V_Up );

	// Note: The end, and how far a cap goes along each axis
	const auto getReach = [&]( float onAxis ) { return fabsf( onAxis ) * m_HalfHeight + sqrtf( Max( 1.0f - onAxis * onAxis, 0.0f ) ) * m_Radius; };
	const Vec3 reach( getReach( along.x ), getReach( along.y ), getReach( along.z ) );
	return BoundingBox{ pose.position - reach, pose.position + reach };
}

MassProperties CylinderCollider::GetMassProperties() const
{
	const float radiusSq = m_Radius * m_Radius;
	const float across   = radiusSq * 0.25f + m_HalfHeight * m_HalfHeight / 3.0f;

	MassProperties result;
	result.volume  = kPi * radiusSq * 2.0f * m_HalfHeight;
	result.inertia = Vec3( across, radiusSq * 0.5f, across );
	return result;
}

bool CylinderCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, GetCylinder( GetPose() ), outHit ) && outHit.distance <= maxDistance;
}

void CylinderCollider::SetShapeSize( const ShapeSize& size, const Vec3& scale )
{
	m_Radius     = Max( size.radius * Max( scale.x, scale.z ), kMinSize );
	m_HalfHeight = Max( size.height * scale.y * 0.5f, kMinSize );
}

Cylinder CylinderCollider::GetCylinder( const RigidTransform& pose ) const
{
	const Vec3 end = pose.rotation.Rotate( Vec3( 0.0f, m_HalfHeight, 0.0f ) );
	return Cylinder( Segment( pose.position - end, pose.position + end ), m_Radius );
}
