#include "matrixTransforms.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <math.h>

Matrix33 LookAt33( const Vec3& forwardDir, const Vec3& upAxis )
{
	// Build a right-handed orthonormal basis from the input direction and
	// world-up.
	// - front points toward the camera look direction.
	// - right is perpendicular to front and up.
	// - up is recomputed to ensure orthogonality.

	const Vec3 front      = forwardDir.LengthSq() > 0.0f ? forwardDir.Normalized() : Vec3::V_Front;
	const Vec3 upAxisNorm = upAxis.LengthSq() > 0.0f ? upAxis.Normalized() : Vec3::V_Up;

	Vec3 right = Cross( front, upAxisNorm );
	if( right.LengthSq() <= 0.0f )
	{
		// Note: front and upAxis are parallel, another axis gives the right
		const Vec3 helper = IsClose( front, Vec3::V_Up, eps_6 ) || IsClose( front, -Vec3::V_Up, eps_6 ) ? Vec3::V_Right : Vec3::V_Up;
		right             = Cross( front, helper );
	}
	right.Normalize();

	const Vec3 up = Cross( right, front ).Normalized();

	// Note: The axes are columns, so the local axes map to world directions and V_Front maps to front
	return Matrix33( right, up, -front );
}

Matrix44 Perspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane )
{
	// Compute a right-handed perspective projection matrix.
	// - Input FOV is expected in radians (vertical FOV).
	// - Matrix layout is column-major with column vectors.
	// - NDC Z range is [-1, 1] (OpenGL convention).

	GAIA_ASSERT( aspectRatio > eps_6 && nearPlane > eps_6 && farPlane > nearPlane );

	const float tanHalfFovY = tanf( fovRadians * 0.5f );

	Matrix44 projection;
	projection.SetRow( 0, Vec4( 1.0f / ( tanHalfFovY * aspectRatio ), 0.0f, 0.0f, 0.0f ) );
	projection.SetRow( 1, Vec4( 0.0f, 1.0f / tanHalfFovY, 0.0f, 0.0f ) );
	projection.SetRow( 2, Vec4( 0.0f, 0.0f, ( farPlane + nearPlane ) / ( nearPlane - farPlane ), ( 2.0f * farPlane * nearPlane ) / ( nearPlane - farPlane ) ) );
	projection.SetRow( 3, Vec4( 0.0f, 0.0f, -1.0f, 0.0f ) );

	return projection;
}

Matrix44 Orthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane )
{
	GAIA_ASSERT( right != left && top != bottom && farPlane != nearPlane );

	Matrix44 projection;
	projection.SetRow( 0, Vec4( 2.0f / ( right - left ), 0.0f, 0.0f, -( right + left ) / ( right - left ) ) );
	projection.SetRow( 1, Vec4( 0.0f, 2.0f / ( top - bottom ), 0.0f, -( top + bottom ) / ( top - bottom ) ) );
	projection.SetRow( 2, Vec4( 0.0f, 0.0f, -2.0f / ( farPlane - nearPlane ), -( farPlane + nearPlane ) / ( farPlane - nearPlane ) ) );
	projection.SetRow( 3, Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );

	return projection;
}
