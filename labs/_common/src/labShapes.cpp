#include "labShapes.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>

namespace
{
// Note: The side of the square drawn for a plane
constexpr float kPlaneSize = 1.5f;
} // namespace

const char* GetLabShapeName( LabShape shape )
{
	switch( shape )
	{
	case LabShape::Segment:
		return "Segment";
	case LabShape::Ray:
		return "Ray";
	case LabShape::Plane:
		return "Plane";
	case LabShape::Sphere:
		return "Sphere";
	case LabShape::AxisAlignedBox:
		return "Axis aligned box";
	case LabShape::OrientedBox:
		return "Oriented box";
	case LabShape::Capsule:
		return "Capsule";
	case LabShape::Triangle:
		return "Triangle";
	case LabShape::Frustum:
		return "Frustum";
	case LabShape::Count:
		break;
	}
	return "";
}

Segment MakeLabSegment( const Matrix44& matrix )
{
	return Segment( Vec3( -0.8f, 0.0f, 0.0f ), Vec3( 0.8f, 0.0f, 0.0f ) ).Transformed( matrix );
}

Ray MakeLabRay( const Matrix44& matrix )
{
	return Ray( Vec3::V_Zero, Vec3::V_Right ).Transformed( matrix );
}

Plane MakeLabPlane( const Matrix44& matrix )
{
	return Plane( Vec3::V_Up, 0.0f ).Transformed( matrix );
}

Sphere MakeLabSphere( const Matrix44& matrix )
{
	return Sphere( Vec3::V_Zero, 0.6f ).Transformed( matrix );
}

AxisAlignedBox MakeLabAxisAlignedBox( const Matrix44& matrix )
{
	return AxisAlignedBox( Vec3::V_Zero, Vec3( 0.6f, 0.4f, 0.3f ) ).Transformed( matrix );
}

OrientedBox MakeLabOrientedBox( const Matrix44& matrix )
{
	return OrientedBox( Vec3::V_Zero, Matrix33(), Vec3( 0.6f, 0.4f, 0.3f ) ).Transformed( matrix );
}

Capsule MakeLabCapsule( const Matrix44& matrix )
{
	return Capsule( Segment( Vec3( 0.0f, -0.5f, 0.0f ), Vec3( 0.0f, 0.5f, 0.0f ) ), 0.3f ).Transformed( matrix );
}

Triangle MakeLabTriangle( const Matrix44& matrix )
{
	return Triangle( Vec3( -0.7f, -0.5f, 0.0f ), Vec3( 0.7f, -0.5f, 0.0f ), Vec3( 0.0f, 0.7f, 0.0f ) ).Transformed( matrix );
}

Frustum MakeLabFrustum( const Matrix44& matrix )
{
	return Frustum( MakePerspective( ToRadians( 60.0f ), 1.5f, 0.3f, 1.5f ) ).Transformed( matrix );
}

void DrawLabShape( LabShape shape, const Matrix44& matrix, const Color& color )
{
	switch( shape )
	{
	case LabShape::Segment:
	{
		const Segment segment = MakeLabSegment( matrix );
		debugDraw::DrawLine( segment.a, segment.b, color );
		break;
	}
	case LabShape::Ray:
		debugDraw::DrawRay( MakeLabRay( matrix ), 1.5f, color );
		break;
	case LabShape::Plane:
		debugDraw::DrawPlane( MakeLabPlane( matrix ), Vec3( matrix.col[3] ), kPlaneSize, color );
		break;
	case LabShape::Sphere:
		debugDraw::DrawSphere( MakeLabSphere( matrix ), GetScaledTransformFromMatrix44( matrix ).rotation, color );
		break;
	case LabShape::AxisAlignedBox:
		debugDraw::DrawAxisAlignedBox( MakeLabAxisAlignedBox( matrix ), color );
		break;
	case LabShape::OrientedBox:
		debugDraw::DrawOrientedBox( MakeLabOrientedBox( matrix ), color );
		break;
	case LabShape::Capsule:
		debugDraw::DrawCapsule( MakeLabCapsule( matrix ), GetScaledTransformFromMatrix44( matrix ).rotation, color );
		break;
	case LabShape::Triangle:
	{
		const Triangle triangle = MakeLabTriangle( matrix );
		debugDraw::DrawLine( triangle.a, triangle.b, color );
		debugDraw::DrawLine( triangle.b, triangle.c, color );
		debugDraw::DrawLine( triangle.c, triangle.a, color );
		break;
	}
	case LabShape::Frustum:
		debugDraw::DrawFrustum( MakeLabFrustum( matrix ), color );
		break;
	case LabShape::Count:
		break;
	}
}

bool RaycastLabShape( LabShape shape, const Matrix44& matrix, const Ray& ray, RayHit& outHit )
{
	switch( shape )
	{
	case LabShape::Plane:
		return Raycast( ray, MakeLabPlane( matrix ), outHit ) && outHit.point.Distance( Vec3( matrix[3] ) ) <= kPlaneSize * 0.5f;
	case LabShape::Sphere:
		return Raycast( ray, MakeLabSphere( matrix ), outHit );
	case LabShape::AxisAlignedBox:
		return Raycast( ray, MakeLabAxisAlignedBox( matrix ), outHit );
	case LabShape::OrientedBox:
		return Raycast( ray, MakeLabOrientedBox( matrix ), outHit );
	case LabShape::Capsule:
		return Raycast( ray, MakeLabCapsule( matrix ), outHit );
	case LabShape::Triangle:
		return Raycast( ray, MakeLabTriangle( matrix ), outHit );
	default:
		return false;
	}
}

void DrawLabPoint( const Vec3& point, const Color& color )
{
	debugDraw::DrawSphere( Sphere( point, 0.04f ), color, false );
}
