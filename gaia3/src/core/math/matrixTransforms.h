#pragma once

#include <core/math/matrix.h>
#include <core/math/quaternion.h>
#include <core/math/rigidTransform.h>
#include <core/math/scaledTransform.h>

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
Matrix33        Inverse( const Matrix33& matrix );
Matrix44        Inverse( const Matrix44& matrix );
ScaledTransform Inverse( const ScaledTransform& transform );
RigidTransform  Inverse( const RigidTransform& transform );

// Note: Undoes a product: UnTransform( a, a * b ) gives b. It is more exact than Inverse( a ) * ( a * b ) far from the origin, and also works
// for uneven scales, where Inverse doesn't. Asserts that the transform is invertible
ScaledTransform UnTransform( const ScaledTransform& transform, const ScaledTransform& transformed );
RigidTransform  UnTransform( const RigidTransform& transform, const RigidTransform& transformed );

Matrix33 MakeLookAtMatrix33( const Vec3& forwardDir, const Vec3& upAxis );

Matrix44 MakeTranslation( const Vec3& translation );
Matrix44 MakeRotation( const Quat& rotation );
Matrix44 MakeScale( const Vec3& scale );

// Note: The translation of the matrix moves points, but not directions
Vec3 TransformPoint( const Matrix44& matrix, const Vec3& point );
Vec3 TransformDirection( const Matrix44& matrix, const Vec3& direction );
Vec3 TransformPoint( const ScaledTransform& transform, const Vec3& point );
Vec3 TransformDirection( const ScaledTransform& transform, const Vec3& direction );
Vec3 TransformPoint( const RigidTransform& transform, const Vec3& point );
Vec3 TransformDirection( const RigidTransform& transform, const Vec3& direction );

// Note: Asserts that the aspect and the near plane are positive, and that the far plane is beyond the near one
Matrix44 MakePerspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane );

// Note: The planes are distances along -Z
Matrix44 MakeOrthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane );

// Note: An orthographic projection leaves w as it is, and a perspective one takes it from the depth
bool IsOrthographic( const Matrix44& projection );

// Note: Turns a transform made in the world into the same one seen from space: Inverse( space ) * transform * space
Matrix44 TransformInSpace( const Matrix44& transform, const Matrix44& space );

// Note: The matrix that turns normals, the inverse transpose without the translation. Returns false when the matrix has no inverse
bool GetNormalMatrix( const Matrix44& matrix, Matrix33& outNormalMatrix );

// Note: The most that the matrix stretches any direction. It is exact without shear, and never too small with it
float GetMaxScale( const Matrix44& matrix );

// Note: Sorts the axes by size, the largest first, and sets the third one so they stay right-handed. Only for axes of length 1 at right
// angles whose sign doesn't matter, like eigenvectors or the axes of a box
void SortAxesBySize( Matrix33& axes, Vec3& sizes );

// Note: The eigenvectors and eigenvalues of a symmetric matrix, the largest first. The vectors are columns, at right angles and
// right-handed
void GetEigenDecomposition( const Matrix33& symmetric, Matrix33& outVectors, Vec3& outValues );
