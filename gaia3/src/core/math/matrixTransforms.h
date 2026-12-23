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

// Note: Undoes transform * other, so it gives other back from what that makes. As the inverse of transform times transformed, but by
// their distance, as far from the origin the product would round more. Also right for a scale that isn't the same on every axis, where
// the inverse isn't. Asserts the transform is invertible
ScaledTransform UnTransform( const ScaledTransform& transform, const ScaledTransform& transformed );
RigidTransform  UnTransform( const RigidTransform& transform, const RigidTransform& transformed );

Matrix33 MakeLookAtMatrix33( const Vec3& forwardDir, const Vec3& upAxis );

Matrix44 MakeTranslation( const Vec3& translation );
Matrix44 MakeRotation( const Quat& rotation );
Matrix44 MakeScale( const Vec3& scale );

// Note: A point moves with the matrix's translation, a direction doesn't
Vec3 TransformPoint( const Matrix44& matrix, const Vec3& point );
Vec3 TransformDirection( const Matrix44& matrix, const Vec3& direction );
Vec3 TransformPoint( const ScaledTransform& transform, const Vec3& point );
Vec3 TransformDirection( const ScaledTransform& transform, const Vec3& direction );
Vec3 TransformPoint( const RigidTransform& transform, const Vec3& point );
Vec3 TransformDirection( const RigidTransform& transform, const Vec3& direction );

// Note: Asserts a positive aspect and near plane, and a far plane beyond the near one
Matrix44 MakePerspective( float fovRadians, float aspectRatio, float nearPlane, float farPlane );

// Note: The planes are distances along -Z
Matrix44 MakeOrthographic( float left, float right, float bottom, float top, float nearPlane, float farPlane );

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
