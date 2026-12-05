#include "matrixTransforms.h"

#include <core/log.h>
#include <math/mathHelpers.h>
#include <math/vectorTransforms.h>

#include <math.h>

namespace
{
// Note: 0 for X, 1 for Y and 2 for Z
Matrix44 MakeAxisRotation( int axis, float degrees )
{
	const float c = cosf( ToRadians( degrees ) );
	const float s = sinf( ToRadians( degrees ) );
	const int   a = ( axis + 1 ) % 3;
	const int   b = ( axis + 2 ) % 3;

	Matrix44 matrix;
	( &matrix.col[a].x )[a] = c;
	( &matrix.col[a].x )[b] = s;
	( &matrix.col[b].x )[a] = -s;
	( &matrix.col[b].x )[b] = c;
	return matrix;
}


const int* GetOrderAxes( EulerOrder order )
{
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const u8             index              = static_cast<u8>( order );
	return kAxesByOrder[index < 6 ? index : 0];
}
} // namespace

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

Matrix44 MakeTranslation( const Vec3& translation )
{
	Matrix44 matrix;
	matrix.col[3] = Vec4( translation, 1.0f );
	return matrix;
}

Matrix44 MakeRotation( const Quat& rotation )
{
	return Transform( Vec3::V_Zero, rotation, Vec3::V_One ).ToMatrix44();
}

Matrix44 MakeScale( const Vec3& scale )
{
	Matrix44 matrix;
	matrix.col[0].x = scale.x;
	matrix.col[1].y = scale.y;
	matrix.col[2].z = scale.z;
	return matrix;
}

Vec3 TransformPoint( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

Vec3 TransformDirection( const Matrix44& matrix, const Vec3& direction )
{
	return Vec3( matrix * Vec4( direction, 0.0f ) );
}

Vec3 TransformPoint( const Transform& transform, const Vec3& point )
{
	return transform.position + TransformDirection( transform, point );
}

Vec3 TransformDirection( const Transform& transform, const Vec3& direction )
{
	return transform.rotation.Normalized().Rotate( transform.scale * direction );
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

bool IsOrthographic( const Matrix44& projection )
{
	return projection.col[3].w == 1.0f;
}

Matrix44 TransformInSpace( const Matrix44& transform, const Matrix44& space )
{
	return space.Inverse() * transform * space;
}

Matrix44 MakeEulerRotation( const Vec3& degrees, EulerOrder order )
{
	const int*  axes      = GetOrderAxes( order );
	const float angles[3] = { degrees.x, degrees.y, degrees.z };

	Matrix44 matrix;
	for( int i = 0; i < 3; ++i )
	{
		matrix = MakeAxisRotation( axes[i], angles[axes[i]] ) * matrix;
	}
	return matrix;
}

Vec3 GetEulerDegrees( const Matrix44& rotation, EulerOrder order )
{
	// Note: The matrix is Rk * Rj * Ri, odd shuffles of XYZ flip the signs
	const int*  axes = GetOrderAxes( order );
	const int   i    = axes[0];
	const int   j    = axes[1];
	const int   k    = axes[2];
	const float sign = ( j == ( i + 1 ) % 3 ) ? 1.0f : -1.0f;

	const float sinMiddle = Clamp( -sign * rotation.Get( i, k ), -1.0f, 1.0f );
	float       first     = 0.0f;
	float       last      = 0.0f;
	if( fabsf( sinMiddle ) < 0.99999f )
	{
		first = atan2f( sign * rotation.Get( j, k ), rotation.Get( k, k ) );
		last  = atan2f( sign * rotation.Get( i, j ), rotation.Get( i, i ) );
	}
	else
	{
		last = atan2f( -sign * rotation.Get( j, i ), rotation.Get( j, j ) );
	}

	float angles[3] = {};
	angles[i]       = ToDegrees( first );
	angles[j]       = ToDegrees( asinf( sinMiddle ) );
	angles[k]       = ToDegrees( last );
	return Vec3( angles[0], angles[1], angles[2] );
}
