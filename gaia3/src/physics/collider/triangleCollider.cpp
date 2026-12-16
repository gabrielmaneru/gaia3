#include "triangleCollider.h"

TriangleCollider::TriangleCollider( const Triangle& triangle )
    : m_Triangle( triangle )
{
	SetPose( RigidTransform( ( triangle.a + triangle.b + triangle.c ) * Scalar( 1.0f / 3.0f ), Quat::V_Identity ) );
}

Vec3 TriangleCollider::GetSupportPoint( const Vec3& direction ) const
{
	const float a = m_Triangle.a.Dot( direction );
	const float b = m_Triangle.b.Dot( direction );
	const float c = m_Triangle.c.Dot( direction );
	if( a >= b && a >= c )
		return m_Triangle.a;

	return b >= c ? m_Triangle.b : m_Triangle.c;
}

bool TriangleCollider::GetFaceToward( const Vec3& direction, ShapeFace& outFace ) const
{
	outFace = ShapeFace{ { m_Triangle.a, m_Triangle.b, m_Triangle.c }, m_Triangle.GetNormal() };
	return true;
}

bool TriangleCollider::Raycast( const Ray& ray, float maxDistance, RayHit& outHit ) const
{
	return ::Raycast( ray, m_Triangle, outHit ) && outHit.distance <= maxDistance;
}
