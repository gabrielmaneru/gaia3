#pragma once

#include <core/types.h>
#include <math/matrix.h>
#include <math/quaternion.h>
#include <math/transform.h>

inline Matrix33 Transpose( const Matrix33& matrix )
{
	Matrix33 transposed = matrix;
	transposed.Transpose();
	return transposed;
}

inline Matrix44 Transpose( const Matrix44& matrix )
{
	Matrix44 transposed = matrix;
	transposed.Transpose();
	return transposed;
}

// Note: Asserts the matrix or transform is invertible
Matrix33  Inverse( const Matrix33& matrix );
Matrix44  Inverse( const Matrix44& matrix );
Transform Inverse( const Transform& transform );

// Note: A negative determinant flips the X scale
Transform GetTransformFromMatrix44( const Matrix44& matrix );
Matrix44 GetMatrix44FromTransform( const Transform& transform );

// Note: The matrix should be a rotation, the quaternion comes back normalized
Quat GetQuatFromMatrix33( const Matrix33& m );
Matrix33 GetMatrix33FromQuat( const Quat& rotation );

Matrix33 LookAt33( const Vec3& forwardDir, const Vec3& upAxis );

Matrix44 MakeTranslation( const Vec3& translation );
Matrix44 MakeRotation( const Quat& rotation );
Matrix44 MakeScale( const Vec3& scale );

// Note: A point moves with the matrix's translation, a direction doesn't
Vec3 TransformPoint( const Matrix44& matrix, const Vec3& point );
Vec3 TransformDirection( const Matrix44& matrix, const Vec3& direction );
Vec3 TransformPoint( const Transform& transform, const Vec3& point );
Vec3 TransformDirection( const Transform& transform, const Vec3& direction );

// Note: Asserts a positive aspect and near plane, and a far plane beyond the near one
Matrix44 Perspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane );

// Note: The planes are distances along -Z
Matrix44 Orthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane );

// Note: An orthographic projection keeps w, a perspective one takes it from depth
bool IsOrthographic( const Matrix44& projection );

// Note: A transform made in the world, seen from inside space, space's inverse times transform times space
Matrix44 TransformInSpace( const Matrix44& transform, const Matrix44& space );

// Note: The inverse transpose of the linear part, which turns normals, false for a matrix that flattens
bool GetNormalMatrix( const Matrix44& matrix, Matrix33& outNormalMatrix );

// Note: How far the matrix stretches any direction at most, exact without shear and never less with it
float GetMaxScale( const Matrix44& matrix );

// Note: Largest size first, each column swapped along with its size, then the third column set to the cross of the
// first two so they never mirror. Only for unit columns at right angles whose sign doesn't matter, like eigenvectors
// or a box's axes
void SortAxesBySize( Matrix33& axes, Vec3& sizes );

// Note: The directions a symmetric matrix only stretches, as columns at right angles and right handed, with how much
// it stretches each, largest first
void GetEigenDecomposition( const Matrix33& symmetric, Matrix33& outVectors, Vec3& outValues );

// Note: The axis turned around first comes first, XYZ turns around X, then Y, then Z
enum class EulerOrder : u8
{
	XYZ,
	XZY,
	YZX,
	YXZ,
	ZXY,
	ZYX
};

// Note: Degrees
Matrix44 MakeEulerRotation( const Vec3& degrees, EulerOrder order );

// Note: Degrees. Where the middle turn is a quarter, the first angle is 0 and the last takes the whole turn
Vec3 GetEulerDegrees( const Matrix44& rotation, EulerOrder order );
