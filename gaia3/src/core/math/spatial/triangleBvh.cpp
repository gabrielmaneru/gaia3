#include "triangleBvh.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

#include <cfloat>

void TriangleBvh::SetMesh( std::vector<Vec3> positions, std::vector<u32> indices )
{
	m_Positions = std::move( positions );
	m_Indices   = std::move( indices );
	m_Tree.Clear();
	m_bTreeBuilt = false;
}

void TriangleBvh::Clear()
{
	SetMesh( {}, {} );
}

Triangle TriangleBvh::GetTriangle( u32 triangle ) const
{
	return Triangle( m_Positions[m_Indices[triangle * 3]], m_Positions[m_Indices[triangle * 3 + 1]], m_Positions[m_Indices[triangle * 3 + 2]] );
}

void TriangleBvh::BuildTree() const
{
	if( m_bTreeBuilt )
		return;

	std::vector<BoundingBox> bounds( GetTriangleCount() );
	for( u32 triangle = 0; triangle < bounds.size(); ++triangle )
	{
		for( u32 corner = 0; corner < 3; ++corner )
		{
			bounds[triangle].Add( m_Positions[m_Indices[triangle * 3 + corner]] );
		}
	}
	m_Tree.Build( bounds );
	m_bTreeBuilt = true;
}

std::vector<u32> TriangleBvh::Query( const AxisAlignedBox& box ) const
{
	BuildTree();
	return m_Tree.Query( box );
}

bool TriangleBvh::RaycastLocal( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle, BvhStats* outStats ) const
{
	if( IsEmpty() )
		return false;

	BuildTree();
	auto testTriangleFn = [&]( u32 triangle, float& distance ) {
		RayHit hit;
		if( !::Raycast( ray, GetTriangle( triangle ), hit ) || hit.distance > distance )
			return false;

		distance    = hit.distance;
		outHit      = hit;
		outTriangle = triangle;
		return true;
	};
	return m_Tree.Raycast( ray, maxDistance, testTriangleFn, outStats );
}

bool TriangleBvh::RaycastWorld( const Ray& ray, const Matrix44& modelMatrix, float maxDistance, RayHit& outHit, u32& outTriangle ) const
{
	Matrix33 normalMatrix;
	if( !GetNormalMatrix( modelMatrix, normalMatrix ) )
		return false;

	// Note: The local ray's direction is normalized again, so its distances aren't those of the world. The world hit comes from the local
	// point instead
	const Ray localRay = ray.Transformed( Inverse( modelMatrix ) );
	RayHit    localHit;
	if( !RaycastLocal( localRay, FLT_MAX, localHit, outTriangle ) )
		return false;

	const Vec3  point    = TransformPoint( modelMatrix, localHit.point );
	const float distance = ( point - ray.origin ).Dot( ray.direction );
	if( distance > maxDistance )
		return false;

	outHit.distance = distance;
	outHit.point    = point;
	outHit.normal   = Normalize( normalMatrix * localHit.normal );
	return true;
}
