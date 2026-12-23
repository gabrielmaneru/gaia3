#include "matrixTransforms.h"

#include <core/math/conversions.h>
#include <core/math/mathDefines.h>
#include <core/math/mathHelpers.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <math.h>
#include <utility>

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

ScaledTransform Inverse( const ScaledTransform& transform )
{
	GAIA_ASSERT( transform.IsInvertible() );

	const Quat inverseRotation = Normalize( transform.rotation ).Inverse();
	const Vec3 inverseScale( 1.0f / transform.scale.x, 1.0f / transform.scale.y, 1.0f / transform.scale.z );
	const Vec3 inversePosition = inverseScale * inverseRotation.Rotate( -transform.position );

	return ScaledTransform( inversePosition, inverseRotation, inverseScale );
}

RigidTransform Inverse( const RigidTransform& transform )
{
	const Quat inverseRotation = Normalize( transform.rotation ).Inverse();
	return RigidTransform( inverseRotation.Rotate( -transform.position ), inverseRotation );
}

ScaledTransform UnTransform( const ScaledTransform& transform, const ScaledTransform& transformed )
{
	GAIA_ASSERT( transform.IsInvertible() );

	const Quat inverseRotation = Normalize( transform.rotation ).Inverse();
	const Vec3 inverseScale( 1.0f / transform.scale.x, 1.0f / transform.scale.y, 1.0f / transform.scale.z );
	const Vec3 position = inverseScale * inverseRotation.Rotate( transformed.position - transform.position );

	return ScaledTransform( position, Normalize( inverseRotation * transformed.rotation ), inverseScale * transformed.scale );
}

RigidTransform UnTransform( const RigidTransform& transform, const RigidTransform& transformed )
{
	const Quat inverse = transform.rotation.Inverse();
	return RigidTransform( inverse.Rotate( transformed.position - transform.position ), inverse * transformed.rotation );
}

Matrix33 MakeLookAtMatrix33( const Vec3& forwardDir, const Vec3& upAxis )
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

Vec3 TransformPoint( const ScaledTransform& transform, const Vec3& point )
{
	return transform.position + TransformDirection( transform, point );
}

Vec3 TransformDirection( const ScaledTransform& transform, const Vec3& direction )
{
	return Normalize( transform.rotation ).Rotate( transform.scale * direction );
}

Vec3 TransformPoint( const RigidTransform& transform, const Vec3& point )
{
	return transform.position + TransformDirection( transform, point );
}

Vec3 TransformDirection( const RigidTransform& transform, const Vec3& direction )
{
	return Normalize( transform.rotation ).Rotate( direction );
}

Matrix44 MakePerspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane )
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

Matrix44 MakeOrthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane )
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
	const Matrix33 linear( matrix );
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
