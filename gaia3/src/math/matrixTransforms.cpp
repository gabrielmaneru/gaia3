#include "matrixTransforms.h"

#include <core/log.h>
#include <math/mathDefines.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <math.h>
#include <utility>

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
	matrix[a][a] = c;
	matrix[a][b] = s;
	matrix[b][a] = -s;
	matrix[b][b] = c;
	return matrix;
}

const int* GetOrderAxes( EulerOrder order )
{
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const u8             index              = static_cast<u8>( order );
	return kAxesByOrder[index < 6 ? index : 0];
}
} // namespace

Matrix33 Inverse( const Matrix33& matrix )
{
	GAIA_ASSERT( matrix.IsInvertible() );

	const float c00 = matrix.m11 * matrix.m22 - matrix.m12 * matrix.m21;
	const float c01 = matrix.m12 * matrix.m20 - matrix.m10 * matrix.m22;
	const float c02 = matrix.m10 * matrix.m21 - matrix.m11 * matrix.m20;

	const float c10 = matrix.m02 * matrix.m21 - matrix.m01 * matrix.m22;
	const float c11 = matrix.m00 * matrix.m22 - matrix.m02 * matrix.m20;
	const float c12 = matrix.m01 * matrix.m20 - matrix.m00 * matrix.m21;

	const float c20 = matrix.m01 * matrix.m12 - matrix.m02 * matrix.m11;
	const float c21 = matrix.m02 * matrix.m10 - matrix.m00 * matrix.m12;
	const float c22 = matrix.m00 * matrix.m11 - matrix.m01 * matrix.m10;

	const Vec3 Inv0( c00, c01, c02 );
	const Vec3 Inv1( c10, c11, c12 );
	const Vec3 Inv2( c20, c21, c22 );

	const float det = matrix.m00 * c00 + matrix.m01 * c01 + matrix.m02 * c02;

	Matrix33 inverse( Inv0, Inv1, Inv2 );

	const Scalar invDet( 1.0f / det );

	return inverse * invDet;
}

Matrix44 Inverse( const Matrix44& matrix )
{
	GAIA_ASSERT( matrix.IsInvertible() );

	const float c00 = matrix.m22 * matrix.m33 - matrix.m23 * matrix.m32;
	const float c02 = matrix.m21 * matrix.m33 - matrix.m23 * matrix.m31;
	const float c03 = matrix.m21 * matrix.m32 - matrix.m22 * matrix.m31;
	const float c04 = matrix.m12 * matrix.m33 - matrix.m13 * matrix.m32;
	const float c06 = matrix.m11 * matrix.m33 - matrix.m13 * matrix.m31;
	const float c07 = matrix.m11 * matrix.m32 - matrix.m12 * matrix.m31;
	const float c08 = matrix.m12 * matrix.m23 - matrix.m13 * matrix.m22;
	const float c10 = matrix.m11 * matrix.m23 - matrix.m13 * matrix.m21;
	const float c11 = matrix.m11 * matrix.m22 - matrix.m12 * matrix.m21;
	const float c12 = matrix.m02 * matrix.m33 - matrix.m03 * matrix.m32;
	const float c14 = matrix.m01 * matrix.m33 - matrix.m03 * matrix.m31;
	const float c15 = matrix.m01 * matrix.m32 - matrix.m02 * matrix.m31;
	const float c16 = matrix.m02 * matrix.m23 - matrix.m03 * matrix.m22;
	const float c18 = matrix.m01 * matrix.m23 - matrix.m03 * matrix.m21;
	const float c19 = matrix.m01 * matrix.m22 - matrix.m02 * matrix.m21;

	const float c20 = matrix.m02 * matrix.m13 - matrix.m03 * matrix.m12;
	const float c22 = matrix.m01 * matrix.m13 - matrix.m03 * matrix.m11;
	const float c23 = matrix.m01 * matrix.m12 - matrix.m02 * matrix.m11;

	const Vec4 fac0( c00, c00, c02, c03 );
	const Vec4 fac1( c04, c04, c06, c07 );
	const Vec4 fac2( c08, c08, c10, c11 );
	const Vec4 fac3( c12, c12, c14, c15 );
	const Vec4 fac4( c16, c16, c18, c19 );
	const Vec4 fac5( c20, c20, c22, c23 );

	const Vec4 vec0( matrix.m01, matrix.m00, matrix.m00, matrix.m00 );
	const Vec4 vec1( matrix.m11, matrix.m10, matrix.m10, matrix.m10 );
	const Vec4 vec2( matrix.m21, matrix.m20, matrix.m20, matrix.m20 );
	const Vec4 vec3( matrix.m31, matrix.m30, matrix.m30, matrix.m30 );

	const Vec4 inv0( vec1 * fac0 - vec2 * fac1 + vec3 * fac2 );
	const Vec4 inv1( vec0 * fac0 - vec2 * fac3 + vec3 * fac4 );
	const Vec4 inv2( vec0 * fac1 - vec1 * fac3 + vec3 * fac5 );
	const Vec4 inv3( vec0 * fac2 - vec1 * fac4 + vec2 * fac5 );

	const Vec4 signA( +1, -1, +1, -1 );
	const Vec4 signB( -1, +1, -1, +1 );

	Matrix44 inverse( inv0 * signA, inv1 * signB, inv2 * signA, inv3 * signB );

	const float  det = Dot( matrix.col[0], inverse.GetRow( 0 ) );
	const Scalar invDet( 1.0f / det );

	return inverse * invDet;
}

Transform Inverse( const Transform& transform )
{
	GAIA_ASSERT( transform.IsInvertible() );

	const Quat inverseRotation = Normalize( transform.rotation ).Inverse();
	const Vec3 inverseScale( 1.0f / transform.scale.x, 1.0f / transform.scale.y, 1.0f / transform.scale.z );
	const Vec3 inversePosition = inverseScale * inverseRotation.Rotate( -transform.position );

	return Transform( inversePosition, inverseRotation, inverseScale );
}

Transform GetTransformFromMatrix44( const Matrix44& matrix )
{
	Vec3 columns[3] = { Vec3( matrix.col[0] ), Vec3( matrix.col[1] ), Vec3( matrix.col[2] ) };
	Vec3 scale( columns[0].Length(), columns[1].Length(), columns[2].Length() );
	if( Dot( Cross( columns[0], columns[1] ), columns[2] ) < 0.0f )
	{
		scale.x = -scale.x;
	}

	for( int i = 0; i < 3; ++i )
	{
		const float length = i == 0 ? scale.x : ( i == 1 ? scale.y : scale.z );
		columns[i]         = fabsf( length ) > eps_6 ? columns[i] * Scalar( 1.0f / length ) : Vec3::V_Zero;
	}

	return Transform( Vec3( matrix.col[3] ), GetQuatFromMatrix33( Matrix33( columns[0], columns[1], columns[2] ) ), scale );
}

Matrix44 GetMatrix44FromTransform( const Transform& transform )
{
	const Matrix33 rotation = GetMatrix33FromQuat( transform.rotation );
	return Matrix44( Vec4( rotation.col[0] * Scalar( transform.scale.x ), 0.0f ),
	                 Vec4( rotation.col[1] * Scalar( transform.scale.y ), 0.0f ),
	                 Vec4( rotation.col[2] * Scalar( transform.scale.z ), 0.0f ),
	                 Vec4( transform.position, 1.0f ) );
}

Quat GetQuatFromMatrix33( const Matrix33& m )
{
	const float trace = m.m00 + m.m11 + m.m22;

	Quat q;
	if( trace > 0.0f )
	{
		const float s = sqrtf( trace + 1.0f ) * 2.0f;
		q.w           = 0.25f * s;
		q.x           = ( m.m21 - m.m12 ) / s;
		q.y           = ( m.m02 - m.m20 ) / s;
		q.z           = ( m.m10 - m.m01 ) / s;
	}
	else if( m.m00 > m.m11 && m.m00 > m.m22 )
	{
		const float s = sqrtf( 1.0f + m.m00 - m.m11 - m.m22 ) * 2.0f;
		q.w           = ( m.m21 - m.m12 ) / s;
		q.x           = 0.25f * s;
		q.y           = ( m.m01 + m.m10 ) / s;
		q.z           = ( m.m02 + m.m20 ) / s;
	}
	else if( m.m11 > m.m22 )
	{
		const float s = sqrtf( 1.0f + m.m11 - m.m00 - m.m22 ) * 2.0f;
		q.w           = ( m.m02 - m.m20 ) / s;
		q.x           = ( m.m01 + m.m10 ) / s;
		q.y           = 0.25f * s;
		q.z           = ( m.m12 + m.m21 ) / s;
	}
	else
	{
		const float s = sqrtf( 1.0f + m.m22 - m.m00 - m.m11 ) * 2.0f;
		q.w           = ( m.m10 - m.m01 ) / s;
		q.x           = ( m.m02 + m.m20 ) / s;
		q.y           = ( m.m12 + m.m21 ) / s;
		q.z           = 0.25f * s;
	}

	return Normalize( q );
}

Matrix33 GetMatrix33FromQuat( const Quat& rotation )
{
	const Quat q = Normalize( rotation );

	const float xx = q.x * q.x;
	const float yy = q.y * q.y;
	const float zz = q.z * q.z;
	const float xy = q.x * q.y;
	const float xz = q.x * q.z;
	const float yz = q.y * q.z;
	const float wx = q.w * q.x;
	const float wy = q.w * q.y;
	const float wz = q.w * q.z;

	return Matrix33( Vec3( 1.0f - 2.0f * ( yy + zz ), 2.0f * ( xy + wz ), 2.0f * ( xz - wy ) ),
	                 Vec3( 2.0f * ( xy - wz ), 1.0f - 2.0f * ( xx + zz ), 2.0f * ( yz + wx ) ),
	                 Vec3( 2.0f * ( xz + wy ), 2.0f * ( yz - wx ), 1.0f - 2.0f * ( xx + yy ) ) );
}

Matrix33 LookAt33( const Vec3& forwardDir, const Vec3& upAxis )
{
	// Build a right-handed orthonormal basis from the input direction and
	// world-up.
	// - front points toward the camera look direction.
	// - right is perpendicular to front and up.
	// - up is recomputed to ensure orthogonality.

	const Vec3 front      = NormalizeSafe( forwardDir, Vec3::V_Front );
	const Vec3 upAxisNorm = NormalizeSafe( upAxis, Vec3::V_Up );

	Vec3 right = Cross( front, upAxisNorm );
	if( right.LengthSq() <= 0.0f )
	{
		// Note: front and upAxis are parallel, another axis gives the right
		const Vec3 helper = IsClose( front, Vec3::V_Up, eps_6 ) || IsClose( front, Vec3::V_Down, eps_6 ) ? Vec3::V_Right : Vec3::V_Up;
		right             = Cross( front, helper );
	}
	right.Normalize();

	const Vec3 up = Normalize( Cross( right, front ) );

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
	return Matrix44( GetMatrix33FromQuat( rotation ) );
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
	return Normalize( transform.rotation ).Rotate( transform.scale * direction );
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
	return Inverse( space ) * transform * space;
}

bool GetNormalMatrix( const Matrix44& matrix, Matrix33& outNormalMatrix )
{
	const Matrix33 linear( Vec3( matrix.col[0] ), Vec3( matrix.col[1] ), Vec3( matrix.col[2] ) );
	if( !linear.IsInvertible() )
		return false;

	outNormalMatrix = Transpose( Inverse( linear ) );
	return true;
}

float GetMaxScale( const Matrix44& matrix )
{
	// Note: The largest stretch is the square root of the largest eigenvalue of the columns' dot products, and no
	// eigenvalue is above the largest row sum of their sizes (Gershgorin). Without shear only the diagonal is left
	const Vec3 columns[3] = { Vec3( matrix.col[0] ), Vec3( matrix.col[1] ), Vec3( matrix.col[2] ) };

	float largest = 0.0f;
	for( const Vec3& column : columns )
	{
		float sum = 0.0f;
		for( const Vec3& other : columns )
		{
			sum += fabsf( column.Dot( other ) );
		}
		largest = Max( largest, sum );
	}
	return sqrtf( largest );
}

void SortAxesBySize( Matrix33& axes, Vec3& sizes )
{
	for( int i = 0; i < 2; ++i )
	{
		for( int j = 0; j < 2 - i; ++j )
		{
			if( sizes[j] < sizes[j + 1] )
			{
				std::swap( sizes[j], sizes[j + 1] );
				std::swap( axes[j], axes[j + 1] );
			}
		}
	}
	axes[2] = Cross( axes[0], axes[1] );
}

void GetEigenDecomposition( const Matrix33& symmetric, Matrix33& outVectors, Vec3& outValues )
{
	// Note: Jacobi's method. Each step turns space in the plane of two axes, by the angle that zeroes the largest entry
	// off the diagonal. The others shrink overall, so the matrix becomes diagonal, its eigenvalues, and the turns
	// gathered in the vectors are its eigenvectors. Entries are [column][row], so [q][p] is row p of column q
	Matrix33 matrix = symmetric;
	Matrix33 vectors;

	// Find the epsilon scale for the stopping test
	float epsScale = 0.0f;
	for( int column = 0; column < 3; ++column )
	{
		for( int row = 0; row < 3; ++row )
		{
			epsScale += fabsf( matrix[column][row] );
		}
	}

	for( int step = 0; step < 50; ++step )
	{
		// Pick the largest entry off the diagonal: [0,1] or [0,2] or [1,2]
		int row = 0;
		int col = 1;
		if( fabsf( matrix[2][0] ) > fabsf( matrix[col][row] ) )
		{
			col = 2;
		}
		if( fabsf( matrix[2][1] ) > fabsf( matrix[col][row] ) )
		{
			row = 1;
			col = 2;
		}
		if( fabsf( matrix[col][row] ) <= eps_6 * epsScale )
			break;

		const float angle = 0.5f * atan2f( 2.0f * matrix[col][row], matrix[col][col] - matrix[row][row] );
		Matrix33    turn;
		turn[row][row] = cosf( angle );
		turn[col][col] = cosf( angle );
		turn[col][row] = sinf( angle );
		turn[row][col] = -sinf( angle );

		matrix  = Transpose( turn ) * matrix * turn;
		vectors = vectors * turn;
	}

	Vec3 values( matrix[0][0], matrix[1][1], matrix[2][2] );
	SortAxesBySize( vectors, values );

	outVectors = vectors;
	outValues  = values;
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
